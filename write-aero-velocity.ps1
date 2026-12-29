<#
  Writes the Aero Velocity workspace.
  Usage: powershell -ExecutionPolicy Bypass -File .\write-aero-velocity.ps1 [-Root <folder>] [-Force]
#>
param(
    [string]$Root = (Get-Location).Path,
    [switch]$Force
)

$ErrorActionPreference = 'Stop'
$files = [ordered]@{}

$files['Cargo.toml'] = @'
[workspace]
members = ["crates/flow-core", "crates/aero-velocity-app"]
resolver = "2"

[workspace.package]
version = "0.1.0"
edition = "2021"

[workspace.dependencies]
anyhow = "1"
rayon = "1.10"
eframe = "0.29"
flow-core = { path = "crates/flow-core" }

[profile.release]
opt-level = 3
lto = "thin"
codegen-units = 1

[profile.dev.package.flow-core]
opt-level = 3
'@

$files['crates/flow-core/Cargo.toml'] = @'
[package]
name = "flow-core"
version.workspace = true
edition.workspace = true

[dependencies]
anyhow.workspace = true
rayon.workspace = true
'@

$files['crates/flow-core/src/lib.rs'] = @'
//! Optical-flow retiming core: motion estimation, frame synthesis, speed curves,
//! beat detection and FFmpeg I/O.

use anyhow::{bail, Context, Result};
use rayon::prelude::*;
use std::io::{ErrorKind, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;

pub const BLOCK_SIZE: usize = 8;
pub const SEARCH_RADIUS: i32 = 6;
pub const PYRAMID_LEVELS: usize = 3;
pub const MIN_SPEED: f64 = 10.0;
pub const MAX_SPEED: f64 = 500.0;
pub const AUDIO_RATE: u32 = 22_050;

// ------------------------------------------------------------------ frames

#[derive(Clone)]
pub struct Frame {
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
}

pub struct Plane {
    pub width: usize,
    pub height: usize,
    pub data: Vec<f32>,
}

impl Plane {
    pub fn luma(frame: &Frame) -> Self {
        let data = frame
            .rgb
            .par_chunks_exact(3)
            .map(|p| 0.2126 * f32::from(p[0]) + 0.7152 * f32::from(p[1]) + 0.0722 * f32::from(p[2]))
            .collect();
        Self { width: frame.width, height: frame.height, data }
    }

    #[inline]
    fn at_clamped(&self, x: isize, y: isize) -> f32 {
        let x = x.clamp(0, self.width as isize - 1) as usize;
        let y = y.clamp(0, self.height as isize - 1) as usize;
        self.data[y * self.width + x]
    }

    pub fn downsample(&self) -> Self {
        let width = (self.width / 2).max(1);
        let height = (self.height / 2).max(1);
        let mut data = vec![0.0f32; width * height];
        data.par_chunks_mut(width).enumerate().for_each(|(y, row)| {
            for (x, out) in row.iter_mut().enumerate() {
                let (sx, sy) = (2 * x as isize, 2 * y as isize);
                *out = 0.25
                    * (self.at_clamped(sx, sy)
                        + self.at_clamped(sx + 1, sy)
                        + self.at_clamped(sx, sy + 1)
                        + self.at_clamped(sx + 1, sy + 1));
            }
        });
        Self { width, height, data }
    }
}

/// Luma pyramid at 1x, 0.5x and 0.25x.
fn pyramid(frame: &Frame) -> Vec<Plane> {
    let mut levels = vec![Plane::luma(frame)];
    for i in 1..PYRAMID_LEVELS {
        let next = levels[i - 1].downsample();
        levels.push(next);
    }
    levels
}

// ------------------------------------------------------------------ optical flow

/// One motion vector per 8x8 block.
pub struct FlowField {
    pub cols: usize,
    pub rows: usize,
    pub vectors: Vec<[f32; 2]>,
}

impl FlowField {
    #[inline]
    fn get(&self, col: usize, row: usize) -> [f32; 2] {
        self.vectors[row * self.cols + col]
    }

    /// Bilinearly interpolates the block vectors at a pixel position.
    #[inline]
    pub fn sample(&self, x: f32, y: f32) -> [f32; 2] {
        let half = (BLOCK_SIZE as f32 - 1.0) * 0.5;
        let gx = ((x - half) / BLOCK_SIZE as f32).clamp(0.0, (self.cols - 1) as f32);
        let gy = ((y - half) / BLOCK_SIZE as f32).clamp(0.0, (self.rows - 1) as f32);
        let (x0, y0) = (gx as usize, gy as usize);
        let (x1, y1) = ((x0 + 1).min(self.cols - 1), (y0 + 1).min(self.rows - 1));
        let (fx, fy) = (gx - x0 as f32, gy - y0 as f32);
        let (a, b) = (self.get(x0, y0), self.get(x1, y0));
        let (c, d) = (self.get(x0, y1), self.get(x1, y1));
        let mix = |i: usize| {
            let top = a[i] + (b[i] - a[i]) * fx;
            let bottom = c[i] + (d[i] - c[i]) * fx;
            top + (bottom - top) * fy
        };
        [mix(0), mix(1)]
    }
}

#[derive(Clone, Copy)]
pub enum CostMetric {
    Sad,
    Zncc,
}

fn block_cost(
    reference: &Plane,
    target: &Plane,
    x0: usize,
    y0: usize,
    dx: i32,
    dy: i32,
    metric: CostMetric,
) -> f32 {
    let w = BLOCK_SIZE.min(reference.width - x0);
    let h = BLOCK_SIZE.min(reference.height - y0);
    let tx = x0 as isize + dx as isize;
    let ty = y0 as isize + dy as isize;
    let inside = tx >= 0
        && ty >= 0
        && tx as usize + w <= target.width
        && ty as usize + h <= target.height;

    let mut a = [0.0f32; BLOCK_SIZE * BLOCK_SIZE];
    let mut b = [0.0f32; BLOCK_SIZE * BLOCK_SIZE];
    for j in 0..h {
        let start = (y0 + j) * reference.width + x0;
        a[j * w..(j + 1) * w].copy_from_slice(&reference.data[start..start + w]);
        if inside {
            let start = (ty as usize + j) * target.width + tx as usize;
            b[j * w..(j + 1) * w].copy_from_slice(&target.data[start..start + w]);
        } else {
            for i in 0..w {
                b[j * w + i] = target.at_clamped(tx + i as isize, ty + j as isize);
            }
        }
    }

    let n = w * h;
    let (a, b) = (&a[..n], &b[..n]);
    match metric {
        CostMetric::Sad => a.iter().zip(b).map(|(p, q)| (*p - *q).abs()).sum::<f32>() / n as f32,
        CostMetric::Zncc => {
            let mean_a = a.iter().sum::<f32>() / n as f32;
            let mean_b = b.iter().sum::<f32>() / n as f32;
            let (mut ab, mut aa, mut bb) = (0.0f32, 0.0f32, 0.0f32);
            for (p, q) in a.iter().zip(b) {
                let (p, q) = (*p - mean_a, *q - mean_b);
                ab += p * q;
                aa += p * p;
                bb += q * q;
            }
            if aa < 1.0 && bb < 1.0 {
                0.0
            } else if aa < 1.0 || bb < 1.0 {
                64.0
            } else {
                (1.0 - ab / (aa * bb).sqrt()) * 64.0
            }
        }
    }
}

fn parabolic_offset(left: f32, centre: f32, right: f32) -> f32 {
    let curvature = left - 2.0 * centre + right;
    if curvature <= 1e-6 || centre > left || centre > right {
        0.0
    } else {
        (0.5 * (left - right) / curvature).clamp(-0.5, 0.5)
    }
}

fn match_level(
    reference: &Plane,
    target: &Plane,
    coarse: Option<&FlowField>,
    penalty: f32,
    metric: CostMetric,
) -> FlowField {
    let cols = reference.width.div_ceil(BLOCK_SIZE);
    let rows = reference.height.div_ceil(BLOCK_SIZE);
    let mut vectors = vec![[0.0f32; 2]; cols * rows];
    vectors.par_iter_mut().enumerate().for_each(|(index, out)| {
        let (x0, y0) = ((index % cols) * BLOCK_SIZE, (index / cols) * BLOCK_SIZE);
        let guess: [f32; 2] = coarse.map_or([0.0, 0.0], |field| {
            let half = (BLOCK_SIZE as f32 - 1.0) * 0.5;
            let v = field.sample((x0 as f32 + half) * 0.5, (y0 as f32 + half) * 0.5);
            [v[0] * 2.0, v[1] * 2.0]
        });
        let cost = |dx: i32, dy: i32| block_cost(reference, target, x0, y0, dx, dy, metric);
        let penalised = |dx: i32, dy: i32| {
            cost(dx, dy) + penalty * (dx as f32 - guess[0]).hypot(dy as f32 - guess[1])
        };

        let (gx, gy) = (guess[0].round() as i32, guess[1].round() as i32);
        let mut best = (0, 0);
        let mut best_score = penalised(0, 0);
        for dy in gy - SEARCH_RADIUS..=gy + SEARCH_RADIUS {
            for dx in gx - SEARCH_RADIUS..=gx + SEARCH_RADIUS {
                let score = penalised(dx, dy);
                if score < best_score {
                    best_score = score;
                    best = (dx, dy);
                }
            }
        }

        let centre = cost(best.0, best.1);
        let sx = parabolic_offset(cost(best.0 - 1, best.1), centre, cost(best.0 + 1, best.1));
        let sy = parabolic_offset(cost(best.0, best.1 - 1), centre, cost(best.0, best.1 + 1));
        *out = [best.0 as f32 + sx, best.1 as f32 + sy];
    });
    FlowField { cols, rows, vectors }
}

fn neighbours(field: &FlowField, index: usize) -> [[f32; 2]; 9] {
    let col = (index % field.cols) as isize;
    let row = (index / field.cols) as isize;
    std::array::from_fn(|k| {
        let c = (col + (k % 3) as isize - 1).clamp(0, field.cols as isize - 1) as usize;
        let r = (row + (k / 3) as isize - 1).clamp(0, field.rows as isize - 1) as usize;
        field.get(c, r)
    })
}

/// 3x3 vector median to reject outliers.
fn vector_median(field: &FlowField) -> FlowField {
    let vectors = (0..field.vectors.len())
        .into_par_iter()
        .map(|index| {
            let near = neighbours(field, index);
            let spread = |v: [f32; 2]| {
                near.iter()
                    .map(|o| (v[0] - o[0]).abs() + (v[1] - o[1]).abs())
                    .sum::<f32>()
            };
            let mut best = near[4];
            let mut best_spread = spread(best);
            for v in near {
                let s = spread(v);
                if s < best_spread {
                    best = v;
                    best_spread = s;
                }
            }
            best
        })
        .collect();
    FlowField { cols: field.cols, rows: field.rows, vectors }
}

/// Edge-preserving smoothing: similar vectors are averaged, different ones are not.
fn bilateral(field: &FlowField, smoothness: f32) -> FlowField {
    let sigma = 0.25 + 2.0 * smoothness;
    let denom = 2.0 * sigma * sigma;
    let vectors = (0..field.vectors.len())
        .into_par_iter()
        .map(|index| {
            let near = neighbours(field, index);
            let centre = near[4];
            let mut sum = [0.0f32; 2];
            let mut total = 0.0f32;
            for (k, v) in near.iter().enumerate() {
                let spatial: f32 = if k == 4 {
                    1.0
                } else if k % 2 == 1 {
                    0.6
                } else {
                    0.4
                };
                let distance = (v[0] - centre[0]).powi(2) + (v[1] - centre[1]).powi(2);
                let weight = spatial * (-distance / denom).exp();
                sum[0] += weight * v[0];
                sum[1] += weight * v[1];
                total += weight;
            }
            [sum[0] / total, sum[1] / total]
        })
        .collect();
    FlowField { cols: field.cols, rows: field.rows, vectors }
}

fn estimate_flow(from: &[Plane], to: &[Plane], smoothness: f32, metric: CostMetric) -> FlowField {
    let penalty = 0.15 + 1.2 * smoothness;
    let refine = |level: usize, coarse: Option<&FlowField>| {
        let raw = match_level(&from[level], &to[level], coarse, penalty, metric);
        bilateral(&vector_median(&raw), smoothness)
    };
    let coarsest = PYRAMID_LEVELS - 1;
    let mut field = refine(coarsest, None);
    for level in (0..coarsest).rev() {
        field = refine(level, Some(&field));
    }
    field
}

/// Hard cuts need both a large pixel difference and a large histogram change.
pub fn is_scene_cut(a: &Plane, b: &Plane, sensitivity: f32) -> bool {
    let n = a.data.len().max(1) as f32;
    let mad = a
        .data
        .par_iter()
        .zip(&b.data)
        .map(|(p, q)| (*p - *q).abs())
        .sum::<f32>()
        / n;
    let histogram = |plane: &Plane| {
        let mut bins = [0.0f32; 64];
        for &v in &plane.data {
            bins[(v as usize / 4).min(63)] += 1.0;
        }
        bins
    };
    let (ha, hb) = (histogram(a), histogram(b));
    let delta = 0.5 * ha.iter().zip(&hb).map(|(p, q)| (*p - *q).abs()).sum::<f32>() / n;
    let s = sensitivity.clamp(0.0, 1.0);
    mad > 55.0 - 50.0 * s && delta > 0.65 - 0.6 * s
}

// ------------------------------------------------------------------ synthesis

#[derive(Clone, Copy, PartialEq)]
pub struct FlowSettings {
    /// 0..1
    pub smoothness: f32,
    /// Shutter angle in degrees, 0..360.
    pub shutter_angle: f32,
    /// 0..1
    pub cut_sensitivity: f32,
    /// Forward-backward error in pixels above which a pixel counts as occluded.
    pub occlusion_threshold: f32,
}

impl Default for FlowSettings {
    fn default() -> Self {
        Self {
            smoothness: 0.5,
            shutter_angle: 0.0,
            cut_sensitivity: 0.5,
            occlusion_threshold: 1.5,
        }
    }
}

/// Motion between two neighbouring source frames. `None` marks a scene cut.
pub struct FramePair {
    motion: Option<(FlowField, FlowField)>,
}

impl FramePair {
    pub fn analyze(a: &Frame, b: &Frame, settings: &FlowSettings) -> Self {
        let (pa, pb) = rayon::join(|| pyramid(a), || pyramid(b));
        if is_scene_cut(&pa[0], &pb[0], settings.cut_sensitivity) {
            return Self { motion: None };
        }
        // SAD is fast; switch to ZNCC when brightness shifts (flashes, fades).
        let mean = |p: &Plane| p.data.iter().sum::<f32>() / p.data.len() as f32;
        let top = PYRAMID_LEVELS - 1;
        let metric = if (mean(&pa[top]) - mean(&pb[top])).abs() > 6.0 {
            CostMetric::Zncc
        } else {
            CostMetric::Sad
        };
        let motion = rayon::join(
            || estimate_flow(&pa, &pb, settings.smoothness, metric),
            || estimate_flow(&pb, &pa, settings.smoothness, metric),
        );
        Self { motion: Some(motion) }
    }

    /// Renders the frame at `alpha` between `a` and `b`. `step` is the number of
    /// source frames covered by one output frame and scales the motion blur.
    pub fn synthesize(
        &self,
        a: &Frame,
        b: &Frame,
        alpha: f32,
        step: f32,
        settings: &FlowSettings,
    ) -> Frame {
        let alpha = alpha.clamp(0.0, 1.0);
        let nearest = if alpha < 0.5 { a } else { b };
        let Some((forward, backward)) = &self.motion else {
            return nearest.clone();
        };
        let (width, height) = (a.width, a.height);
        let threshold = settings.occlusion_threshold;
        let mut rgb = vec![0u8; width * height * 3];
        rgb.par_chunks_mut(width * 3).enumerate().for_each(|(y, row)| {
            for (x, out) in row.chunks_exact_mut(3).enumerate() {
                let p = [x as f32, y as f32];
                let s0 = trace(forward, p, alpha);
                let s1 = trace(backward, p, 1.0 - alpha);
                // hidden0: only frame A sees this. hidden1: only frame B sees it.
                let hidden0 = is_occluded(forward, backward, s0, threshold)
                    || !in_bounds(s1, width, height);
                let hidden1 = is_occluded(backward, forward, s1, threshold)
                    || !in_bounds(s0, width, height);
                let c0 = sample_rgb(a, s0[0], s0[1]);
                let c1 = sample_rgb(b, s1[0], s1[1]);
                let weight = blend_weight(alpha, hidden0, hidden1, c0, c1);
                for i in 0..3usize {
                    out[i] = (c0[i] + (c1[i] - c0[i]) * weight).round().clamp(0.0, 255.0) as u8;
                }
            }
        });
        let frame = Frame { width, height, rgb };
        let blur = settings.shutter_angle / 360.0 * step;
        if blur > 0.0 {
            motion_blur(&frame, forward, blur)
        } else {
            frame
        }
    }
}

/// Finds the source position that lands on `p` after moving `t` along its flow.
fn trace(flow: &FlowField, p: [f32; 2], t: f32) -> [f32; 2] {
    let mut s = p;
    for _ in 0..3 {
        let v = flow.sample(s[0], s[1]);
        s = [p[0] - t * v[0], p[1] - t * v[1]];
    }
    s
}

/// |F(x) + R(x + F(x))| > threshold
fn is_occluded(flow: &FlowField, reverse: &FlowField, x: [f32; 2], threshold: f32) -> bool {
    let f = flow.sample(x[0], x[1]);
    let r = reverse.sample(x[0] + f[0], x[1] + f[1]);
    (f[0] + r[0]).hypot(f[1] + r[1]) > threshold
}

fn in_bounds(p: [f32; 2], width: usize, height: usize) -> bool {
    p[0] >= 0.0 && p[1] >= 0.0 && p[0] <= (width - 1) as f32 && p[1] <= (height - 1) as f32
}

/// Weight of frame B in the blend.
fn blend_weight(alpha: f32, hidden0: bool, hidden1: bool, c0: [f32; 3], c1: [f32; 3]) -> f32 {
    if alpha <= 0.0 || alpha >= 1.0 {
        return alpha;
    }
    let nearest = if alpha < 0.5 { 0.0 } else { 1.0 };
    match (hidden0, hidden1) {
        (true, false) => 0.0,
        (false, true) => 1.0,
        (true, true) => nearest,
        (false, false) => {
            // Where the two warps disagree, favour one of them to avoid ghosting.
            let difference = (0..3usize).map(|i| (c0[i] - c1[i]).abs()).sum::<f32>() / 3.0;
            let ghost = ((difference - 24.0) / 40.0).clamp(0.0, 1.0);
            alpha + (nearest - alpha) * ghost
        }
    }
}

#[inline]
fn sample_rgb(frame: &Frame, x: f32, y: f32) -> [f32; 3] {
    let x = x.clamp(0.0, (frame.width - 1) as f32);
    let y = y.clamp(0.0, (frame.height - 1) as f32);
    let (x0, y0) = (x as usize, y as usize);
    let (x1, y1) = ((x0 + 1).min(frame.width - 1), (y0 + 1).min(frame.height - 1));
    let (fx, fy) = (x - x0 as f32, y - y0 as f32);
    let texel =
        |tx: usize, ty: usize, c: usize| f32::from(frame.rgb[(ty * frame.width + tx) * 3 + c]);
    std::array::from_fn(|c| {
        let top = texel(x0, y0, c) + (texel(x1, y0, c) - texel(x0, y0, c)) * fx;
        let bottom = texel(x0, y1, c) + (texel(x1, y1, c) - texel(x0, y1, c)) * fx;
        top + (bottom - top) * fy
    })
}

fn motion_blur(frame: &Frame, flow: &FlowField, scale: f32) -> Frame {
    let (width, height) = (frame.width, frame.height);
    let mut rgb = vec![0u8; frame.rgb.len()];
    rgb.par_chunks_mut(width * 3).enumerate().for_each(|(y, row)| {
        for (x, out) in row.chunks_exact_mut(3).enumerate() {
            let v = flow.sample(x as f32, y as f32);
            let blur = [v[0] * scale, v[1] * scale];
            let taps = (blur[0].hypot(blur[1]).ceil() as usize + 1).min(16);
            let mut sum = [0.0f32; 3];
            for tap in 0..taps {
                let t = if taps > 1 {
                    tap as f32 / (taps - 1) as f32 - 0.5
                } else {
                    0.0
                };
                let c = sample_rgb(frame, x as f32 + blur[0] * t, y as f32 + blur[1] * t);
                for i in 0..3usize {
                    sum[i] += c[i];
                }
            }
            for i in 0..3usize {
                out[i] = (sum[i] / taps as f32).round() as u8;
            }
        }
    });
    Frame { width, height, rgb }
}

// ------------------------------------------------------------------ speed curve

#[derive(Clone, Copy, Debug)]
pub struct Keyframe {
    /// Output (timeline) time in seconds.
    pub time: f64,
    /// Speed in percent.
    pub speed: f64,
}

/// Monotone cubic Hermite speed curve. Always holds at least one keyframe.
#[derive(Clone, Debug)]
pub struct SpeedCurve {
    keys: Vec<Keyframe>,
}

impl SpeedCurve {
    pub fn constant(speed: f64) -> Self {
        let speed = speed.clamp(MIN_SPEED, MAX_SPEED);
        Self { keys: vec![Keyframe { time: 0.0, speed }] }
    }

    pub fn from_keys(points: &[(f64, f64)]) -> Self {
        let mut curve = Self { keys: Vec::new() };
        for &(time, speed) in points {
            curve.insert(time, speed);
        }
        if curve.keys.is_empty() {
            Self::constant(100.0)
        } else {
            curve
        }
    }

    pub fn keys(&self) -> &[Keyframe] {
        &self.keys
    }

    pub fn insert(&mut self, time: f64, speed: f64) -> usize {
        let key = Keyframe {
            time: time.max(0.0),
            speed: speed.clamp(MIN_SPEED, MAX_SPEED),
        };
        let index = self.keys.partition_point(|k| k.time < key.time - 1e-3);
        if self.keys.get(index).is_some_and(|k| (k.time - key.time).abs() <= 1e-3) {
            self.keys[index] = key;
        } else {
            self.keys.insert(index, key);
        }
        index
    }

    /// Moves a keyframe without letting it pass its neighbours.
    pub fn move_key(&mut self, index: usize, time: f64, speed: f64) {
        if index >= self.keys.len() {
            return;
        }
        let low = if index == 0 { 0.0 } else { self.keys[index - 1].time + 0.01 };
        let high = self.keys.get(index + 1).map_or(f64::MAX, |k| k.time - 0.01);
        self.keys[index] = Keyframe {
            time: time.max(low).min(high.max(low)),
            speed: speed.clamp(MIN_SPEED, MAX_SPEED),
        };
    }

    pub fn remove(&mut self, index: usize) {
        if self.keys.len() > 1 && index < self.keys.len() {
            self.keys.remove(index);
        }
    }

    pub fn speed_at(&self, t: f64) -> f64 {
        let k = &self.keys;
        let upper = k.partition_point(|key| key.time <= t);
        if upper == 0 {
            return k[0].speed;
        }
        if upper == k.len() {
            return k[k.len() - 1].speed;
        }
        let (i, j) = (upper - 1, upper);
        let h = k[j].time - k[i].time;
        let u = (t - k[i].time) / h;
        let (u2, u3) = (u * u, u * u * u);
        let value = (2.0 * u3 - 3.0 * u2 + 1.0) * k[i].speed
            + (u3 - 2.0 * u2 + u) * h * self.tangent(i)
            + (-2.0 * u3 + 3.0 * u2) * k[j].speed
            + (u3 - u2) * h * self.tangent(j);
        value.clamp(MIN_SPEED, MAX_SPEED)
    }

    /// Fritsch-Carlson tangent, so a ramp never overshoots its keyframes.
    fn tangent(&self, i: usize) -> f64 {
        if i == 0 || i + 1 >= self.keys.len() {
            return 0.0;
        }
        let (p, c, n) = (self.keys[i - 1], self.keys[i], self.keys[i + 1]);
        let (h0, h1) = (c.time - p.time, n.time - c.time);
        let (d0, d1) = ((c.speed - p.speed) / h0, (n.speed - c.speed) / h1);
        if d0 * d1 <= 0.0 {
            return 0.0;
        }
        let (w0, w1) = (2.0 * h1 + h0, h1 + 2.0 * h0);
        (w0 + w1) / (w0 / d0 + w1 / d1)
    }

    pub fn constant_speed(&self) -> Option<f64> {
        let first = self.keys[0].speed;
        self.keys
            .iter()
            .all(|k| (k.speed - first).abs() < 0.01)
            .then_some(first)
    }

    /// Source time consumed between output times `t` and `t + dt`.
    fn advance(&self, t: f64, dt: f64) -> f64 {
        self.speed_at(t + 0.5 * dt) / 100.0 * dt
    }

    /// Source time shown at output time `out_time`.
    pub fn src_time(&self, out_time: f64) -> f64 {
        let steps = (out_time.max(0.0) * 240.0).ceil() as usize;
        if steps == 0 {
            return 0.0;
        }
        let dt = out_time / steps as f64;
        (0..steps).map(|i| self.advance(i as f64 * dt, dt)).sum()
    }

    /// Source timestamp of every output frame until the source is used up.
    pub fn timestamps(&self, src_duration: f64, out_fps: f64) -> Vec<f64> {
        const SUBSTEPS: usize = 4;
        let dt = 1.0 / (out_fps * SUBSTEPS as f64);
        let mut times = Vec::new();
        let mut source = 0.0f64;
        let mut step = 0usize;
        while source < src_duration - 1e-9 {
            times.push(source);
            for _ in 0..SUBSTEPS {
                source += self.advance(step as f64 * dt, dt);
                step += 1;
            }
        }
        times
    }

    pub fn output_duration(&self, src_duration: f64) -> f64 {
        self.timestamps(src_duration, 60.0).len() as f64 / 60.0
    }
}

// ------------------------------------------------------------------ beat detection

/// Iterative radix-2 FFT. The length must be a power of two.
fn fft(re: &mut [f32], im: &mut [f32]) {
    let n = re.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let (ws, wc) = (-std::f32::consts::TAU / len as f32).sin_cos();
        for start in (0..n).step_by(len) {
            let (mut cr, mut ci) = (1.0f32, 0.0f32);
            for k in 0..len / 2 {
                let a = start + k;
                let b = a + len / 2;
                let tr = re[b] * cr - im[b] * ci;
                let ti = re[b] * ci + im[b] * cr;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
                let next = cr * wc - ci * ws;
                ci = cr * ws + ci * wc;
                cr = next;
            }
        }
        len <<= 1;
    }
}

/// Spectral-flux onsets with adaptive peak picking. Returns seconds.
pub fn detect_beats(samples: &[f32], sample_rate: u32) -> Vec<f64> {
    const WINDOW: usize = 1024;
    const HOP: usize = 512;
    if samples.len() < WINDOW {
        return Vec::new();
    }
    let hann: Vec<f32> = (0..WINDOW)
        .map(|i| 0.5 - 0.5 * (std::f32::consts::TAU * i as f32 / WINDOW as f32).cos())
        .collect();
    let count = (samples.len() - WINDOW) / HOP + 1;
    let spectra: Vec<Vec<f32>> = (0..count)
        .into_par_iter()
        .map(|f| {
            let mut re: Vec<f32> = samples[f * HOP..f * HOP + WINDOW]
                .iter()
                .zip(&hann)
                .map(|(s, w)| s * w)
                .collect();
            let mut im = vec![0.0f32; WINDOW];
            fft(&mut re, &mut im);
            (0..WINDOW / 2)
                .map(|k| (1.0f32 + re[k].hypot(im[k])).ln())
                .collect::<Vec<f32>>()
        })
        .collect();

    // Bins under 200 Hz (kick and bass) count three times.
    let low_bins = (200.0 * WINDOW as f64 / f64::from(sample_rate)) as usize;
    let mut flux = vec![0.0f32; spectra.len()];
    for i in 1..spectra.len() {
        flux[i] = spectra[i]
            .iter()
            .zip(&spectra[i - 1])
            .enumerate()
            .map(|(k, (now, before))| {
                let weight: f32 = if k <= low_bins { 3.0 } else { 1.0 };
                weight * (*now - *before).max(0.0)
            })
            .sum();
    }

    let seconds_per_hop = HOP as f64 / f64::from(sample_rate);
    let context = (0.5 / seconds_per_hop) as usize;
    let global_mean = flux.iter().sum::<f32>() / flux.len() as f32;
    let mut beats: Vec<f64> = Vec::new();
    for i in 1..flux.len() {
        let window = &flux[i.saturating_sub(context)..(i + context + 1).min(flux.len())];
        let mean = window.iter().sum::<f32>() / window.len() as f32;
        let variance =
            window.iter().map(|v| (*v - mean).powi(2)).sum::<f32>() / window.len() as f32;
        let threshold = mean + 1.3 * variance.sqrt() + 0.5 * global_mean;
        let near = &flux[i.saturating_sub(3)..(i + 4).min(flux.len())];
        let is_peak = near.iter().all(|v| *v <= flux[i]);
        let time = (i * HOP + WINDOW / 2) as f64 / f64::from(sample_rate);
        let spaced = beats.last().map_or(true, |last| time - last >= 0.25);
        if is_peak && spaced && flux[i] > threshold {
            beats.push(time);
        }
    }
    beats
}

// ------------------------------------------------------------------ ffmpeg

fn tool(name: &str) -> Command {
    #[cfg_attr(not(windows), allow(unused_mut))]
    let mut command = Command::new(name);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        command.creation_flags(0x0800_0000); // CREATE_NO_WINDOW
    }
    command
}

fn drain_stderr(child: &mut Child) -> Option<JoinHandle<String>> {
    child.stderr.take().map(|mut pipe| {
        std::thread::spawn(move || {
            let mut bytes = Vec::new();
            let _ = pipe.read_to_end(&mut bytes);
            String::from_utf8_lossy(&bytes).trim().to_string()
        })
    })
}

fn join_log(log: &mut Option<JoinHandle<String>>) -> String {
    log.take()
        .and_then(|handle| handle.join().ok())
        .unwrap_or_default()
}

#[derive(Clone, Debug)]
pub struct VideoInfo {
    pub width: usize,
    pub height: usize,
    pub fps: f64,
    /// Exact rational frame rate as FFmpeg reports it.
    pub fps_expr: String,
    pub duration: f64,
    pub has_audio: bool,
}

fn ffprobe(path: &Path, query: &[&str]) -> Result<String> {
    let output = tool("ffprobe")
        .args(["-v", "error"])
        .args(query)
        .args(["-of", "default=noprint_wrappers=1"])
        .arg(path)
        .output()
        .context("could not start ffprobe (is it on PATH?)")?;
    if !output.status.success() {
        bail!("ffprobe failed: {}", String::from_utf8_lossy(&output.stderr).trim());
    }
    Ok(String::from_utf8_lossy(&output.stdout).into_owned())
}

fn parse_rate(text: &str) -> Option<(String, f64)> {
    let (n, d) = text.split_once('/')?;
    let rate = n.parse::<f64>().ok()? / d.parse::<f64>().ok()?;
    (rate.is_finite() && rate > 0.0).then(|| (text.to_string(), rate))
}

pub fn probe(path: &Path) -> Result<VideoInfo> {
    let entries = "stream=width,height,avg_frame_rate,r_frame_rate,duration:stream_tags=rotate:stream_side_data=rotation:format=duration";
    let text = ffprobe(path, &["-select_streams", "v:0", "-show_entries", entries])?;
    let (mut width, mut height) = (0usize, 0usize);
    let (mut duration, mut rotation) = (0.0f64, 0.0f64);
    let mut average = None;
    let mut real = None;
    for (key, value) in text.lines().filter_map(|l| l.trim().split_once('=')) {
        match key {
            "width" => width = value.parse().unwrap_or(0),
            "height" => height = value.parse().unwrap_or(0),
            "avg_frame_rate" => average = parse_rate(value),
            "r_frame_rate" => real = parse_rate(value),
            "duration" if duration <= 0.0 => duration = value.parse().unwrap_or(0.0),
            "rotation" | "TAG:rotate" => rotation = value.parse().unwrap_or(rotation),
            _ => {}
        }
    }
    let (fps_expr, fps) = average.or(real).context("could not read the frame rate")?;
    // FFmpeg auto-rotates on decode, so swap dimensions for portrait phone clips.
    if (rotation.abs() % 180.0 - 90.0).abs() < 1.0 {
        std::mem::swap(&mut width, &mut height);
    }
    if width == 0 || height == 0 {
        bail!("no video stream found");
    }
    if duration <= 0.0 {
        bail!("could not read the duration");
    }
    let audio = ffprobe(path, &["-select_streams", "a", "-show_entries", "stream=index"])?;
    let has_audio = audio.contains("index=");
    Ok(VideoInfo { width, height, fps, fps_expr, duration, has_audio })
}

/// Decodes audio to mono f32 at `AUDIO_RATE`.
pub fn decode_audio(path: &Path) -> Result<Vec<f32>> {
    let output = tool("ffmpeg")
        .args(["-v", "error", "-nostdin", "-i"])
        .arg(path)
        .args(["-vn", "-ac", "1", "-ar"])
        .arg(AUDIO_RATE.to_string())
        .args(["-f", "f32le", "pipe:1"])
        .output()
        .context("could not start ffmpeg (is it on PATH?)")?;
    if !output.status.success() {
        bail!("audio decode failed: {}", String::from_utf8_lossy(&output.stderr).trim());
    }
    Ok(output
        .stdout
        .chunks_exact(4)
        .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        .collect())
}

/// Decodes up to two consecutive frames starting at source frame `index`.
pub fn extract_pair(
    path: &Path,
    info: &VideoInfo,
    index: usize,
    width: usize,
    height: usize,
) -> Result<(Frame, Option<Frame>)> {
    let seek = ((index as f64 - 0.25) / info.fps).max(0.0);
    let filter = format!("fps={},scale={}:{}", info.fps_expr, width, height);
    let output = tool("ffmpeg")
        .args(["-v", "error", "-nostdin", "-ss"])
        .arg(format!("{seek:.6}"))
        .arg("-i")
        .arg(path)
        .args(["-map", "0:v:0", "-vf"])
        .arg(filter)
        .args(["-frames:v", "2", "-f", "rawvideo", "-pix_fmt", "rgb24", "pipe:1"])
        .output()
        .context("could not start ffmpeg (is it on PATH?)")?;
    let mut frames = output
        .stdout
        .chunks_exact(width * height * 3)
        .map(|c| Frame { width, height, rgb: c.to_vec() });
    let first = frames.next().context("no frame at this position")?;
    Ok((first, frames.next()))
}

pub struct FrameReader {
    child: Child,
    stdout: ChildStdout,
    log: Option<JoinHandle<String>>,
    width: usize,
    height: usize,
    count: usize,
}

impl FrameReader {
    pub fn open(path: &Path, info: &VideoInfo) -> Result<Self> {
        let mut child = tool("ffmpeg")
            .args(["-v", "error", "-nostdin", "-i"])
            .arg(path)
            .args(["-map", "0:v:0", "-vf"])
            .arg(format!("fps={}", info.fps_expr))
            .args(["-f", "rawvideo", "-pix_fmt", "rgb24", "pipe:1"])
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .context("could not start the ffmpeg decoder")?;
        let stdout = child.stdout.take().context("decoder stdout unavailable")?;
        let log = drain_stderr(&mut child);
        Ok(Self {
            child,
            stdout,
            log,
            width: info.width,
            height: info.height,
            count: 0,
        })
    }

    pub fn next_frame(&mut self) -> Result<Option<Frame>> {
        let mut rgb = vec![0u8; self.width * self.height * 3];
        match self.stdout.read_exact(&mut rgb) {
            Ok(()) => {
                self.count += 1;
                Ok(Some(Frame { width: self.width, height: self.height, rgb }))
            }
            Err(e) if e.kind() == ErrorKind::UnexpectedEof => {
                let status = self.child.wait().context("waiting for the decoder")?;
                if !status.success() || self.count == 0 {
                    bail!("video decode failed: {}", join_log(&mut self.log));
                }
                Ok(None)
            }
            Err(e) => Err(e).context("reading decoded video"),
        }
    }
}

impl Drop for FrameReader {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

pub struct FrameWriter {
    child: Child,
    stdin: Option<ChildStdin>,
    log: Option<JoinHandle<String>>,
}

impl FrameWriter {
    /// `audio` is the source file plus its tempo filter.
    pub fn create(
        output: &Path,
        width: usize,
        height: usize,
        fps: u32,
        duration: f64,
        audio: Option<(&Path, String)>,
    ) -> Result<Self> {
        let mut command = tool("ffmpeg");
        command
            .args(["-v", "error", "-n", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s"])
            .arg(format!("{width}x{height}"))
            .arg("-r")
            .arg(fps.to_string())
            .args(["-i", "pipe:0"]);
        if let Some((source, _)) = &audio {
            command.arg("-i").arg(source);
        }
        command.args(["-map", "0:v:0"]);
        if let Some((_, filter)) = &audio {
            // -t rather than -shortest, which can close the pipe before the last frame.
            command
                .args(["-map", "1:a:0", "-af"])
                .arg(filter)
                .args(["-c:a", "aac", "-b:a", "192k", "-t"])
                .arg(format!("{duration:.6}"));
        }
        command
            .args(["-vf", "crop=trunc(iw/2)*2:trunc(ih/2)*2"])
            .args(["-c:v", "libx264", "-crf", "16", "-pix_fmt", "yuv420p"])
            .args(["-movflags", "+faststart"])
            .arg(output)
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::piped());
        let mut child = command.spawn().context("could not start the ffmpeg encoder")?;
        let stdin = child.stdin.take();
        let log = drain_stderr(&mut child);
        Ok(Self { child, stdin, log })
    }

    pub fn write_frame(&mut self, frame: &Frame) -> Result<()> {
        let stdin = self.stdin.as_mut().context("encoder already closed")?;
        if stdin.write_all(&frame.rgb).is_err() {
            self.stdin = None;
            let _ = self.child.wait();
            bail!("video encoder stopped: {}", join_log(&mut self.log));
        }
        Ok(())
    }

    pub fn finish(mut self) -> Result<()> {
        drop(self.stdin.take());
        let status = self.child.wait().context("waiting for the encoder")?;
        if !status.success() {
            bail!("video encode failed: {}", join_log(&mut self.log));
        }
        Ok(())
    }
}

impl Drop for FrameWriter {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// Chains atempo stages so each stays inside the 0.5 to 2.0 range.
fn atempo_filter(mut factor: f64) -> String {
    let mut parts = Vec::new();
    while factor < 0.5 {
        parts.push("atempo=0.5".to_string());
        factor /= 0.5;
    }
    while factor > 2.0 {
        parts.push("atempo=2.0".to_string());
        factor /= 2.0;
    }
    parts.push(format!("atempo={factor:.6}"));
    parts.join(",")
}

// ------------------------------------------------------------------ render

pub struct RenderJob {
    pub input: PathBuf,
    pub output: PathBuf,
    pub info: VideoInfo,
    pub curve: SpeedCurve,
    pub target_fps: u32,
    pub flow: FlowSettings,
}

/// Returns `Ok(false)` when cancelled. Partial output is removed.
pub fn render(
    job: &RenderJob,
    cancel: &AtomicBool,
    progress: impl FnMut(usize, usize),
) -> Result<bool> {
    if job.output.exists() {
        bail!("output already exists: {}", job.output.display());
    }
    let result = render_frames(job, cancel, progress);
    if !matches!(result, Ok(true)) {
        let _ = std::fs::remove_file(&job.output);
    }
    result
}

fn render_frames(
    job: &RenderJob,
    cancel: &AtomicBool,
    mut progress: impl FnMut(usize, usize),
) -> Result<bool> {
    let info = &job.info;
    let out_fps = f64::from(job.target_fps);
    let times = job.curve.timestamps(info.duration, out_fps);
    if times.is_empty() {
        bail!("the source clip has no duration");
    }
    // Source audio is kept only at constant speed; ramps are muted.
    let audio = match job.curve.constant_speed() {
        Some(speed) if info.has_audio => {
            Some((job.input.as_path(), atempo_filter(speed / 100.0)))
        }
        _ => None,
    };

    let mut reader = FrameReader::open(&job.input, info)?;
    let mut current = reader.next_frame()?.context("the video has no frames")?;
    let mut next = reader.next_frame()?;
    let mut index = 0usize;
    let mut pair: Option<FramePair> = None;
    let mut writer = FrameWriter::create(
        &job.output,
        info.width,
        info.height,
        job.target_fps,
        times.len() as f64 / out_fps,
        audio,
    )?;

    for (k, &time) in times.iter().enumerate() {
        if cancel.load(Ordering::Relaxed) {
            return Ok(false);
        }
        let position = time * info.fps;
        let wanted = position.floor() as usize;
        while index < wanted {
            let Some(frame) = next.take() else { break };
            current = frame;
            next = reader.next_frame()?;
            index += 1;
            pair = None;
        }
        if index < wanted {
            break; // source ran out before the probed duration
        }
        let alpha = (position - wanted as f64) as f32;
        let speed = job.curve.speed_at(k as f64 / out_fps);
        let step = (speed / 100.0 * info.fps / out_fps) as f32;
        match &next {
            Some(following) if alpha > 1e-3 || job.flow.shutter_angle > 0.0 => {
                let analysis = pair
                    .get_or_insert_with(|| FramePair::analyze(&current, following, &job.flow));
                let frame = analysis.synthesize(&current, following, alpha, step, &job.flow);
                writer.write_frame(&frame)?;
            }
            _ => writer.write_frame(&current)?,
        }
        progress(k + 1, times.len());
    }
    writer.finish()?;
    Ok(true)
}
'@

$files['crates/aero-velocity-app/Cargo.toml'] = @'
[package]
name = "aero-velocity-app"
version.workspace = true
edition.workspace = true

[[bin]]
name = "aero-velocity"
path = "src/main.rs"

[dependencies]
eframe.workspace = true
flow-core.workspace = true
'@

$files['crates/aero-velocity-app/src/main.rs'] = @'
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use eframe::egui;
use flow_core::{
    decode_audio, detect_beats, extract_pair, probe, render, FlowSettings, Frame, FramePair,
    RenderJob, SpeedCurve, VideoInfo, AUDIO_RATE, MAX_SPEED, MIN_SPEED,
};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::Arc;
use std::thread::{self, JoinHandle};

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1180.0, 780.0])
            .with_min_inner_size([900.0, 620.0])
            .with_drag_and_drop(true),
        ..Default::default()
    };
    eframe::run_native(
        "Aero Velocity",
        options,
        Box::new(|cc| {
            cc.egui_ctx.set_theme(egui::Theme::Dark);
            Ok(Box::new(App::new(cc.egui_ctx.clone())))
        }),
    )
}

enum Msg {
    Video(Result<(PathBuf, VideoInfo), String>),
    Audio(Result<(PathBuf, Vec<f64>), String>),
    Preview(u64, Result<Frame, String>),
    Progress(usize, usize),
    /// `Ok(None)` means the render was cancelled.
    Finished(Result<Option<PathBuf>, String>),
}

#[derive(Clone, Copy, PartialEq)]
struct PreviewRequest {
    generation: u64,
    index: usize,
    alpha: f32,
    step: f32,
    flow: FlowSettings,
}

struct App {
    ctx: egui::Context,
    tx: Sender<Msg>,
    rx: Receiver<Msg>,
    video: Option<(PathBuf, VideoInfo)>,
    audio: Option<PathBuf>,
    beats: Vec<f64>,
    curve: SpeedCurve,
    flow: FlowSettings,
    target_fps: u32,
    playhead: f64,
    drag_key: Option<usize>,
    frozen_span: Option<f64>,
    preview: Option<egui::TextureHandle>,
    preview_busy: bool,
    last_request: Option<PreviewRequest>,
    generation: u64,
    progress: Option<(usize, usize)>,
    cancel: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
    status: String,
}

fn file_name(path: &Path) -> String {
    path.file_name().map_or_else(
        || path.display().to_string(),
        |n| n.to_string_lossy().into_owned(),
    )
}

/// Picks a name next to the source that does not exist yet.
fn free_output_path(input: &Path) -> PathBuf {
    let stem = input.file_stem().and_then(|s| s.to_str()).unwrap_or("output");
    let mut candidate = input.with_file_name(format!("{stem}_velocity.mp4"));
    let mut n = 2;
    while candidate.exists() {
        candidate = input.with_file_name(format!("{stem}_velocity_{n}.mp4"));
        n += 1;
    }
    candidate
}

fn build_preview(path: &Path, info: &VideoInfo, request: PreviewRequest) -> Result<Frame, String> {
    let scale = (640.0 / info.width.max(info.height) as f64).min(1.0);
    let width = ((info.width as f64 * scale).round() as usize).max(16);
    let height = ((info.height as f64 * scale).round() as usize).max(16);
    let (a, b) = extract_pair(path, info, request.index, width, height)
        .map_err(|e| format!("{e:#}"))?;
    Ok(match b {
        Some(b) => FramePair::analyze(&a, &b, &request.flow).synthesize(
            &a,
            &b,
            request.alpha,
            request.step,
            &request.flow,
        ),
        None => a,
    })
}

impl App {
    fn new(ctx: egui::Context) -> Self {
        let (tx, rx) = channel();
        Self {
            ctx,
            tx,
            rx,
            video: None,
            audio: None,
            beats: Vec::new(),
            curve: SpeedCurve::constant(100.0),
            flow: FlowSettings::default(),
            target_fps: 60,
            playhead: 0.0,
            drag_key: None,
            frozen_span: None,
            preview: None,
            preview_busy: false,
            last_request: None,
            generation: 0,
            progress: None,
            cancel: Arc::new(AtomicBool::new(false)),
            worker: None,
            status: "Drop a video to begin".to_string(),
        }
    }

    fn spawn(&self, job: impl FnOnce() -> Msg + Send + 'static) {
        let tx = self.tx.clone();
        let ctx = self.ctx.clone();
        thread::spawn(move || {
            let _ = tx.send(job());
            ctx.request_repaint();
        });
    }

    fn load(&mut self, path: PathBuf) {
        let extension = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        match extension.as_str() {
            "mp4" | "mov" | "mkv" => {
                self.status = format!("Reading {}...", file_name(&path));
                self.spawn(move || {
                    Msg::Video(
                        probe(&path)
                            .map(|info| (path, info))
                            .map_err(|e| format!("{e:#}")),
                    )
                });
            }
            "mp3" | "wav" => {
                self.status = format!("Detecting beats in {}...", file_name(&path));
                self.spawn(move || {
                    Msg::Audio(
                        decode_audio(&path)
                            .map(|samples| (path, detect_beats(&samples, AUDIO_RATE)))
                            .map_err(|e| format!("{e:#}")),
                    )
                });
            }
            _ => self.status = format!("Unsupported file type: {}", file_name(&path)),
        }
    }

    fn poll(&mut self) {
        while let Ok(message) = self.rx.try_recv() {
            match message {
                Msg::Video(Ok((path, info))) => {
                    self.status = format!("Loaded {}", file_name(&path));
                    self.video = Some((path, info));
                    self.generation += 1;
                    self.preview = None;
                    self.playhead = 0.0;
                }
                Msg::Audio(Ok((path, beats))) => {
                    self.status = format!("Found {} beats", beats.len());
                    self.audio = Some(path);
                    self.beats = beats;
                }
                Msg::Video(Err(e)) | Msg::Audio(Err(e)) => self.status = e,
                Msg::Preview(generation, result) => {
                    self.preview_busy = false;
                    if generation != self.generation {
                        continue;
                    }
                    match result {
                        Ok(frame) => {
                            let image = egui::ColorImage::from_rgb(
                                [frame.width, frame.height],
                                &frame.rgb,
                            );
                            self.preview = Some(self.ctx.load_texture(
                                "preview",
                                image,
                                egui::TextureOptions::LINEAR,
                            ));
                        }
                        Err(e) => self.status = format!("Preview: {e}"),
                    }
                }
                Msg::Progress(done, total) => self.progress = Some((done, total)),
                Msg::Finished(result) => {
                    self.progress = None;
                    self.status = match result {
                        Ok(Some(path)) => format!("Saved {}", path.display()),
                        Ok(None) => "Render cancelled".to_string(),
                        Err(e) => format!("Render failed: {e}"),
                    };
                }
            }
        }
    }

    fn source_duration(&self) -> f64 {
        self.video.as_ref().map_or(10.0, |(_, info)| info.duration)
    }

    fn request_preview(&mut self) {
        if self.preview_busy {
            return;
        }
        let Some((path, info)) = self.video.clone() else {
            return;
        };
        let source = self.curve.src_time(self.playhead).clamp(0.0, info.duration);
        let position = source * info.fps;
        let last = (info.duration * info.fps).floor().max(1.0) as usize - 1;
        let index = (position.floor() as usize).min(last);
        let speed = self.curve.speed_at(self.playhead);
        let request = PreviewRequest {
            generation: self.generation,
            index,
            alpha: (position - index as f64).clamp(0.0, 1.0) as f32,
            step: (speed / 100.0 * info.fps / f64::from(self.target_fps)) as f32,
            flow: self.flow,
        };
        if self.last_request == Some(request) {
            return;
        }
        self.preview_busy = true;
        self.last_request = Some(request);
        self.spawn(move || {
            Msg::Preview(request.generation, build_preview(&path, &info, request))
        });
    }

    fn start_render(&mut self) {
        let Some((input, info)) = self.video.clone() else {
            return;
        };
        let output = free_output_path(&input);
        self.status = format!("Rendering to {}", output.display());
        let job = RenderJob {
            input,
            output,
            info,
            curve: self.curve.clone(),
            target_fps: self.target_fps,
            flow: self.flow,
        };
        self.cancel = Arc::new(AtomicBool::new(false));
        self.progress = Some((0, 1));
        let cancel = self.cancel.clone();
        let tx = self.tx.clone();
        let ctx = self.ctx.clone();
        self.worker = Some(thread::spawn(move || {
            let result = render(&job, &cancel, |done, total| {
                let _ = tx.send(Msg::Progress(done, total));
                ctx.request_repaint();
            });
            let message = result
                .map(|completed| completed.then(|| job.output.clone()))
                .map_err(|e| format!("{e:#}"));
            let _ = tx.send(Msg::Finished(message));
            ctx.request_repaint();
        }));
    }

    /// Speeds up into a beat, then drops to slow motion on it.
    fn apply_beat_drop(&mut self) {
        if self.beats.is_empty() {
            self.curve = SpeedCurve::from_keys(&[
                (0.0, 100.0),
                (0.8, 100.0),
                (1.2, 350.0),
                (1.5, 25.0),
                (3.0, 25.0),
                (3.5, 100.0),
            ]);
            return;
        }
        let duration = self.source_duration();
        let mut keys = vec![(0.0, 100.0)];
        let mut free_from = 0.4;
        for &beat in &self.beats {
            if beat < free_from {
                continue;
            }
            if beat - 0.35 >= SpeedCurve::from_keys(&keys).output_duration(duration) {
                break;
            }
            keys.extend([
                (beat - 0.35, 100.0),
                (beat - 0.08, 350.0),
                (beat + 0.12, 30.0),
                (beat + 0.55, 30.0),
            ]);
            free_from = beat + 1.1;
        }
        self.curve = SpeedCurve::from_keys(&keys);
    }

    fn settings_panel(&mut self, ui: &mut egui::Ui) {
        ui.heading("Optical Flow");
        ui.add(egui::Slider::new(&mut self.flow.smoothness, 0.0..=1.0).text("Smoothness"));
        ui.add(
            egui::Slider::new(&mut self.flow.shutter_angle, 0.0..=360.0)
                .text("Motion Blur Shutter"),
        );
        ui.add(
            egui::Slider::new(&mut self.flow.cut_sensitivity, 0.0..=1.0).text("Cut Sensitivity"),
        );
        ui.horizontal(|ui| {
            ui.label("Target FPS");
            for fps in [60u32, 120, 240] {
                ui.selectable_value(&mut self.target_fps, fps, fps.to_string());
            }
        });

        ui.separator();
        ui.heading("Presets");
        if ui.button("Constant 25%").clicked() {
            self.curve = SpeedCurve::constant(25.0);
        }
        if ui.button("Beat Drop Ramp").clicked() {
            self.apply_beat_drop();
        }
        if ui.button("Smooth 120fps").clicked() {
            self.curve = SpeedCurve::constant(100.0);
            self.target_fps = 120;
        }

        ui.separator();
        ui.label(if self.curve.constant_speed().is_some() {
            "Source audio: time-stretched"
        } else {
            "Source audio: muted (speed ramp)"
        });
        if let Some((done, total)) = self.progress {
            let fraction = done as f32 / total.max(1) as f32;
            ui.add(egui::ProgressBar::new(fraction).text(format!("{done} / {total}")));
            if ui.button("Cancel").clicked() {
                self.cancel.store(true, Ordering::Relaxed);
            }
        } else if ui
            .add_enabled(self.video.is_some(), egui::Button::new("Render"))
            .clicked()
        {
            self.start_render();
        }
    }

    fn curve_editor(&mut self, ui: &mut egui::Ui, span: f64, output_duration: f64) {
        ui.label("Speed %  (click: add keyframe, drag: move, right-click: delete)");
        let size = egui::vec2(ui.available_width(), 220.0);
        let (response, painter) = ui.allocate_painter(size, egui::Sense::click_and_drag());
        let outer = response.rect;
        let plot = egui::Rect::from_min_max(
            outer.min + egui::vec2(40.0, 8.0),
            outer.max - egui::vec2(10.0, 18.0),
        );

        // Logarithmic speed axis so slow-motion values stay easy to edit.
        let log_min = (MIN_SPEED as f32).ln();
        let log_range = (MAX_SPEED as f32).ln() - log_min;
        let x_of = |t: f64| plot.left() + (t / span) as f32 * plot.width();
        let y_of = |s: f64| plot.bottom() - ((s as f32).ln() - log_min) / log_range * plot.height();
        let time_of = |x: f32| f64::from(((x - plot.left()) / plot.width()).clamp(0.0, 1.0)) * span;
        let speed_of = |y: f32| {
            let unit = ((plot.bottom() - y) / plot.height()).clamp(0.0, 1.0);
            f64::from((log_min + unit * log_range).exp())
        };
        let hit = |pos: egui::Pos2, curve: &SpeedCurve| {
            curve
                .keys()
                .iter()
                .position(|k| egui::pos2(x_of(k.time), y_of(k.speed)).distance(pos) <= 9.0)
        };

        if response.drag_started_by(egui::PointerButton::Primary) {
            if let Some(origin) = ui.input(|i| i.pointer.press_origin()) {
                self.drag_key = hit(origin, &self.curve);
                if self.drag_key.is_some() {
                    self.frozen_span = Some(span);
                }
            }
        }
        if let (Some(index), Some(pos)) = (self.drag_key, response.interact_pointer_pos()) {
            self.curve.move_key(index, time_of(pos.x), speed_of(pos.y));
        }
        if response.drag_stopped() {
            self.drag_key = None;
            self.frozen_span = None;
        }
        if let Some(pos) = response.interact_pointer_pos() {
            if response.clicked() && hit(pos, &self.curve).is_none() {
                self.curve.insert(time_of(pos.x), speed_of(pos.y));
            }
            if response.secondary_clicked() {
                if let Some(index) = hit(pos, &self.curve) {
                    self.curve.remove(index);
                }
            }
        }

        painter.rect_filled(outer, 4.0, egui::Color32::from_gray(18));
        for speed in [10.0_f64, 25.0, 50.0, 100.0, 200.0, 500.0] {
            let y = y_of(speed);
            let shade = if speed == 100.0 { 80 } else { 42 };
            painter.line_segment(
                [egui::pos2(plot.left(), y), egui::pos2(plot.right(), y)],
                egui::Stroke::new(1.0, egui::Color32::from_gray(shade)),
            );
            painter.text(
                egui::pos2(plot.left() - 4.0, y),
                egui::Align2::RIGHT_CENTER,
                format!("{speed:.0}"),
                egui::FontId::proportional(10.0),
                egui::Color32::GRAY,
            );
        }
        for &beat in self.beats.iter().filter(|b| **b <= span) {
            let x = x_of(beat);
            painter.line_segment(
                [egui::pos2(x, plot.top()), egui::pos2(x, plot.bottom())],
                egui::Stroke::new(1.0, egui::Color32::from_rgba_unmultiplied(255, 170, 40, 90)),
            );
        }
        if output_duration < span {
            let past_end = egui::Rect::from_min_max(
                egui::pos2(x_of(output_duration), plot.top()),
                plot.max,
            );
            painter.rect_filled(past_end, 0.0, egui::Color32::from_black_alpha(120));
        }

        let steps = plot.width().max(2.0) as usize / 2 + 1;
        let line: Vec<egui::Pos2> = (0..=steps)
            .map(|i| {
                let t = span * i as f64 / steps as f64;
                egui::pos2(x_of(t), y_of(self.curve.speed_at(t)))
            })
            .collect();
        painter.add(egui::Shape::line(
            line,
            egui::Stroke::new(2.0, egui::Color32::from_rgb(80, 200, 255)),
        ));
        for key in self.curve.keys() {
            let centre = egui::pos2(x_of(key.time), y_of(key.speed));
            painter.circle_filled(centre, 5.0, egui::Color32::WHITE);
        }
        let px = x_of(self.playhead);
        painter.line_segment(
            [egui::pos2(px, plot.top()), egui::pos2(px, plot.bottom())],
            egui::Stroke::new(1.5, egui::Color32::RED),
        );
        painter.text(
            egui::pos2(plot.right(), outer.bottom() - 16.0),
            egui::Align2::RIGHT_TOP,
            format!("{span:.2} s"),
            egui::FontId::proportional(11.0),
            egui::Color32::GRAY,
        );
        if let Some(pos) = response.hover_pos() {
            painter.text(
                plot.right_top(),
                egui::Align2::RIGHT_TOP,
                format!("{:.2} s  {:.0}%", time_of(pos.x), speed_of(pos.y)),
                egui::FontId::proportional(12.0),
                egui::Color32::WHITE,
            );
        }
    }

    fn preview_panel(&self, ui: &mut egui::Ui) {
        let Some(texture) = &self.preview else {
            let hint = if self.video.is_some() {
                "Building preview..."
            } else {
                "Drop a .mp4 / .mov / .mkv here, plus a .mp3 / .wav for beat markers"
            };
            ui.centered_and_justified(|ui| {
                ui.label(hint);
            });
            return;
        };
        let source = texture.size_vec2();
        let available = ui.available_size();
        let scale = (available.x / source.x).min(available.y / source.y);
        let (rect, _) = ui.allocate_exact_size(available, egui::Sense::hover());
        let image_rect = egui::Rect::from_center_size(rect.center(), source * scale);
        let uv = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
        ui.painter()
            .image(texture.id(), image_rect, uv, egui::Color32::WHITE);
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.poll();
        let dropped: Vec<PathBuf> = ctx.input(|i| {
            i.raw
                .dropped_files
                .iter()
                .filter_map(|f| f.path.clone())
                .collect()
        });
        for path in dropped {
            self.load(path);
        }

        let output_duration = self.curve.output_duration(self.source_duration());
        let last_key = self.curve.keys().last().map_or(0.0, |k| k.time);
        let span = self
            .frozen_span
            .unwrap_or_else(|| output_duration.max(last_key + 0.25).max(0.5));
        self.playhead = self.playhead.clamp(0.0, output_duration);

        egui::TopBottomPanel::top("header").show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.heading("Aero Velocity");
                ui.separator();
                ui.label(self.status.as_str());
            });
            let video = self.video.as_ref().map_or_else(
                || "none".to_string(),
                |(path, info)| {
                    format!(
                        "{} ({}x{}, {:.2} fps, {:.2} s)",
                        file_name(path),
                        info.width,
                        info.height,
                        info.fps,
                        info.duration
                    )
                },
            );
            let audio = self.audio.as_ref().map_or_else(
                || "none".to_string(),
                |path| format!("{} ({} beats)", file_name(path), self.beats.len()),
            );
            ui.label(format!("Video: {video}    Beat track: {audio}"));
        });
        egui::SidePanel::right("settings")
            .default_width(300.0)
            .show(ctx, |ui| self.settings_panel(ui));
        egui::TopBottomPanel::bottom("timeline").show(ctx, |ui| {
            self.curve_editor(ui, span, output_duration);
            ui.horizontal(|ui| {
                ui.label("Scrub");
                ui.spacing_mut().slider_width = (ui.available_width() - 90.0).max(100.0);
                ui.add(
                    egui::Slider::new(&mut self.playhead, 0.0..=output_duration)
                        .suffix(" s")
                        .fixed_decimals(2),
                );
            });
        });
        egui::CentralPanel::default().show(ctx, |ui| self.preview_panel(ui));

        if ctx.input(|i| !i.raw.hovered_files.is_empty()) {
            let layer = egui::LayerId::new(egui::Order::Foreground, egui::Id::new("drop_overlay"));
            let painter = ctx.layer_painter(layer);
            let screen = ctx.screen_rect();
            painter.rect_filled(screen, 0.0, egui::Color32::from_black_alpha(180));
            painter.text(
                screen.center(),
                egui::Align2::CENTER_CENTER,
                "Drop to load",
                egui::FontId::proportional(28.0),
                egui::Color32::WHITE,
            );
        }

        self.request_preview();
    }
}

impl Drop for App {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}
'@

$base = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Root)

if (-not $Force) {
    $existing = @($files.Keys | Where-Object { Test-Path -LiteralPath (Join-Path $base $_) })
    if ($existing.Count -gt 0) {
        throw "These files already exist: $($existing -join ', '). Re-run with -Force to overwrite them."
    }
}

# UTF-8 without a BOM, on both Windows PowerShell 5.1 and PowerShell 7.
$utf8 = New-Object System.Text.UTF8Encoding($false)
foreach ($name in $files.Keys) {
    $path = Join-Path $base $name
    New-Item -ItemType Directory -Force -Path (Split-Path -Parent $path) | Out-Null
    [System.IO.File]::WriteAllText($path, $files[$name] + "`n", $utf8)
    Write-Host "Wrote $name"
}

Write-Host "Done. With ffmpeg and ffprobe on PATH, run: cargo run --release --bin aero-velocity"
