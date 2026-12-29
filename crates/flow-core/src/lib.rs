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
        let half = BLOCK_SIZE as f32 - 0.5;
        let gx = ((x - half) / (BLOCK_SIZE as f32 * 2.0)).clamp(0.0, (self.cols - 1) as f32);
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
            let half = BLOCK_SIZE as f32 - 0.5;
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
        let mut step = 4;
        while step >= 1 {
            let mut improved = true;
            while improved {
                improved = false;
                let (cx, cy) = best;
                for (ox, oy) in [(step, 0), (-step, 0), (0, step), (0, -step)] {
                    let (nx, ny) = (cx + ox, cy + oy);
                    if (nx - gx).abs() <= SEARCH_RADIUS && (ny - gy).abs() <= SEARCH_RADIUS {
                        let score = penalised(nx, ny);
                        if score < best_score {
                            best_score = score;
                            best = (nx, ny);
                            improved = true;
                        }
                    }
                }
            }
            step >>= 1;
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
    for level in (1..coarsest).rev() {
        field = refine(level, Some(&field));
    }
    FlowField {
        cols: field.cols,
        rows: field.rows,
        vectors: field.vectors.into_iter().map(|v| [v[0] * 2.0, v[1] * 2.0]).collect(),
    }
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
    let v = flow.sample(p[0], p[1]);
    [p[0] - t * v[0], p[1] - t * v[1]]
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

fn has_nvenc() -> bool {
    static AVAILABLE: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *AVAILABLE.get_or_init(|| {
        tool("ffmpeg")
            .args(["-v", "error", "-f", "lavfi", "-i", "color=black:s=256x256:d=0.1", "-c:v", "h264_nvenc", "-f", "null", "-"])
            .output()
            .map(|o| o.status.success())
            .unwrap_or(false)
    })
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
            .args(if has_nvenc() { &["-c:v", "h264_nvenc", "-preset", "p4", "-rc", "vbr", "-cq", "18", "-pix_fmt", "yuv420p"][..] } else { &["-c:v", "libx264", "-preset", "fast", "-crf", "16", "-pix_fmt", "yuv420p"][..] })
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
