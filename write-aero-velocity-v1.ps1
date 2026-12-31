#Requires -Version 5.1
<#
    Writes Aero Velocity v1.0.0 into an existing workspace.

    Usage (from the workspace root):
        powershell -ExecutionPolicy Bypass -File .\write-aero-velocity-v1.ps1
    Or:
        .\write-aero-velocity-v1.ps1 -Root C:\path\to\aero-velocity

    Every file that gets replaced is first copied to .backup-<timestamp>\
#>
param([string]$Root = (Get-Location).Path)

$ErrorActionPreference = 'Stop'
$Root = (Resolve-Path -LiteralPath $Root).Path
if (-not (Test-Path -LiteralPath (Join-Path $Root 'Cargo.toml'))) {
    throw "No Cargo.toml in '$Root'. Run this from the workspace root or pass -Root."
}

$Utf8 = New-Object System.Text.UTF8Encoding($false)
$Backup = Join-Path $Root ('.backup-' + (Get-Date -Format 'yyyyMMdd-HHmmss'))

function Write-ProjectFile([string]$Relative, [string]$Content) {
    $Target = Join-Path $Root $Relative
    if (Test-Path -LiteralPath $Target) {
        $Copy = Join-Path $Backup $Relative
        New-Item -ItemType Directory -Force -Path (Split-Path -Parent $Copy) | Out-Null
        Copy-Item -LiteralPath $Target -Destination $Copy
    }
    New-Item -ItemType Directory -Force -Path (Split-Path -Parent $Target) | Out-Null
    $Text = $Content.Replace("`r`n", "`n") + "`n"
    [System.IO.File]::WriteAllText($Target, $Text, $Utf8)
    Write-Host "wrote $Relative"
}

# ---------------------------------------------------------------------------
# Workspace manifest
# ---------------------------------------------------------------------------
Write-ProjectFile 'Cargo.toml' @'
[workspace]
resolver = "2"
members = ["crates/flow-core", "crates/aero-velocity-app"]

[workspace.package]
version = "1.0.0"
edition = "2021"

[profile.release]
opt-level = 3
lto = "thin"
codegen-units = 1
'@

Write-ProjectFile 'crates/flow-core/Cargo.toml' @'
[package]
name = "flow-core"
version.workspace = true
edition.workspace = true

[dependencies]
'@

Write-ProjectFile 'crates/aero-velocity-app/Cargo.toml' @'
[package]
name = "aero-velocity-app"
version.workspace = true
edition.workspace = true

[dependencies]
eframe = "0.29"
flow-core = { path = "../flow-core" }
rfd = "0.15"
'@

# ---------------------------------------------------------------------------
# flow-core
# ---------------------------------------------------------------------------
Write-ProjectFile 'crates/flow-core/src/lib.rs' @'
//! Aero Velocity engine: speed curves, block-matching optical flow,
//! frame synthesis, beat detection and FFmpeg video I/O.

use std::collections::VecDeque;
use std::io::{ErrorKind, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdout, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;

pub type Result<T> = std::result::Result<T, String>;

pub const MIN_SPEED: f64 = 5.0;
pub const MAX_SPEED: f64 = 1000.0;
pub const CANCELLED: &str = "Export cancelled";

const MIN_KEY_GAP: f64 = 0.01;
const MAP_STEP: f64 = 0.002;
const BLOCK: usize = 8;
const LEVELS: usize = 3;
const SAMPLE_RATE: u32 = 22_050;
const HOP: usize = 512;

// ----------------------------------------------------------------- speed curve

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Interpolation {
    Bezier,
    Linear,
    Hold,
}

/// Bezier tangent handle, relative to its keyframe.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Handle {
    /// Fraction of the neighbouring segment's duration (0.001 to 1.0).
    pub influence: f64,
    /// Vertical offset from the keyframe in speed percentage points.
    pub speed_offset: f64,
}

impl Handle {
    fn limited(self) -> Self {
        Self {
            influence: self.influence.clamp(0.001, 1.0),
            speed_offset: self.speed_offset.clamp(-MAX_SPEED, MAX_SPEED),
        }
    }
}

impl Default for Handle {
    fn default() -> Self {
        Self {
            influence: 1.0 / 3.0,
            speed_offset: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Keyframe {
    /// Output-timeline time in seconds.
    pub time: f64,
    /// Playback speed in percent.
    pub speed: f64,
    /// Shape of the segment that starts at this keyframe.
    pub interpolation: Interpolation,
    pub in_handle: Handle,
    pub out_handle: Handle,
}

impl Keyframe {
    pub fn new(time: f64, speed: f64, interpolation: Interpolation) -> Self {
        Self {
            time,
            speed,
            interpolation,
            in_handle: Handle::default(),
            out_handle: Handle::default(),
        }
    }
}

/// Keyframes are never empty and stay sorted by time.
#[derive(Clone, Debug, PartialEq)]
pub struct SpeedCurve {
    keys: Vec<Keyframe>,
}

impl SpeedCurve {
    pub fn constant(speed: f64) -> Self {
        Self {
            keys: vec![Keyframe::new(0.0, speed, Interpolation::Bezier)],
        }
    }

    pub fn from_keys(mut keys: Vec<Keyframe>) -> Self {
        keys.sort_by(|a, b| a.time.total_cmp(&b.time));
        keys.dedup_by(|next, previous| next.time - previous.time < MIN_KEY_GAP);
        if keys.is_empty() {
            return Self::constant(100.0);
        }
        Self { keys }
    }

    pub fn keys(&self) -> &[Keyframe] {
        &self.keys
    }

    pub fn insert(&mut self, key: Keyframe) -> usize {
        let key = Keyframe {
            time: key.time.max(0.0),
            speed: key.speed.clamp(MIN_SPEED, MAX_SPEED),
            ..key
        };
        let existing = self
            .keys
            .iter()
            .position(|other| (other.time - key.time).abs() < MIN_KEY_GAP);
        if let Some(index) = existing {
            self.keys[index].speed = key.speed;
            return index;
        }
        let index = self.keys.partition_point(|other| other.time < key.time);
        self.keys.insert(index, key);
        index
    }

    pub fn remove(&mut self, index: usize) -> bool {
        let removable = self.keys.len() > 1 && index < self.keys.len();
        if removable {
            self.keys.remove(index);
        }
        removable
    }

    /// Moves a keyframe without letting it pass its neighbours.
    pub fn set_point(&mut self, index: usize, time: f64, speed: f64) {
        if index >= self.keys.len() {
            return;
        }
        let low = index
            .checked_sub(1)
            .map_or(0.0, |i| self.keys[i].time + MIN_KEY_GAP);
        let high = self
            .keys
            .get(index + 1)
            .map_or(f64::MAX, |key| key.time - MIN_KEY_GAP);
        let key = &mut self.keys[index];
        key.time = time.max(low).min(high);
        key.speed = speed.clamp(MIN_SPEED, MAX_SPEED);
    }

    pub fn set_in_handle(&mut self, index: usize, handle: Handle) {
        if let Some(key) = self.keys.get_mut(index) {
            key.in_handle = handle.limited();
        }
    }

    pub fn set_out_handle(&mut self, index: usize, handle: Handle) {
        if let Some(key) = self.keys.get_mut(index) {
            key.out_handle = handle.limited();
        }
    }

    pub fn set_interpolation(&mut self, index: usize, interpolation: Interpolation) {
        if let Some(key) = self.keys.get_mut(index) {
            key.interpolation = interpolation;
        }
    }

    /// Speed in percent at an output-timeline time.
    pub fn speed_at(&self, time: f64) -> f64 {
        let next = self.keys.partition_point(|key| key.time <= time);
        if next == 0 {
            return self.keys[0].speed;
        }
        if next == self.keys.len() {
            return self.keys[next - 1].speed;
        }
        segment_speed(&self.keys[next - 1], &self.keys[next], time)
    }
}

fn cubic(p0: f64, p1: f64, p2: f64, p3: f64, u: f64) -> f64 {
    let v = 1.0 - u;
    v * v * v * p0 + 3.0 * v * v * u * p1 + 3.0 * v * u * u * p2 + u * u * u * p3
}

fn segment_speed(a: &Keyframe, b: &Keyframe, time: f64) -> f64 {
    let x = ((time - a.time) / (b.time - a.time)).clamp(0.0, 1.0);
    let value = match a.interpolation {
        Interpolation::Hold => a.speed,
        Interpolation::Linear => a.speed + (b.speed - a.speed) * x,
        Interpolation::Bezier => {
            // x(u) is monotonic for influences in 0..=1, so bisection is safe.
            let x1 = a.out_handle.influence;
            let x2 = 1.0 - b.in_handle.influence;
            let (mut low, mut high) = (0.0_f64, 1.0_f64);
            for _ in 0..24 {
                let middle = 0.5 * (low + high);
                if cubic(0.0, x1, x2, 1.0, middle) < x {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            cubic(
                a.speed,
                a.speed + a.out_handle.speed_offset,
                b.speed + b.in_handle.speed_offset,
                b.speed,
                0.5 * (low + high),
            )
        }
    };
    value.clamp(MIN_SPEED, MAX_SPEED)
}

/// Output time to source time, integrated from a speed curve.
#[derive(Clone, Debug)]
pub struct TimeMap {
    samples: Vec<f64>,
    source_duration: f64,
    output_duration: f64,
}

impl TimeMap {
    pub fn new(curve: &SpeedCurve, source_duration: f64) -> Self {
        let source_duration = source_duration.max(0.0);
        let mut samples = vec![0.0];
        let mut covered = 0.0_f64;
        let mut output_duration = 0.0_f64;
        let mut rate = curve.speed_at(0.0) / 100.0;
        while covered < source_duration {
            let time = samples.len() as f64 * MAP_STEP;
            let next = curve.speed_at(time) / 100.0;
            let advance = 0.5 * (rate + next) * MAP_STEP;
            if covered + advance >= source_duration {
                output_duration =
                    time - MAP_STEP + MAP_STEP * (source_duration - covered) / advance;
            }
            covered += advance;
            rate = next;
            samples.push(covered);
        }
        Self {
            samples,
            source_duration,
            output_duration,
        }
    }

    pub fn output_duration(&self) -> f64 {
        self.output_duration
    }

    pub fn source_at(&self, output_time: f64) -> f64 {
        let last = self.samples.len() - 1;
        let position = (output_time.max(0.0) / MAP_STEP).min(last as f64);
        let index = position.floor() as usize;
        let next = (index + 1).min(last);
        let blend = position - index as f64;
        let value = self.samples[index] + (self.samples[next] - self.samples[index]) * blend;
        value.min(self.source_duration)
    }
}

// ------------------------------------------------------------------ FFmpeg I/O

#[cfg(windows)]
fn hide_console(command: &mut Command) {
    use std::os::windows::process::CommandExt;
    const CREATE_NO_WINDOW: u32 = 0x0800_0000;
    command.creation_flags(CREATE_NO_WINDOW);
}

#[cfg(not(windows))]
fn hide_console(_command: &mut Command) {}

fn tool(name: &str) -> Command {
    let mut command = Command::new(name);
    hide_console(&mut command);
    command.stdin(Stdio::null());
    command
}

fn launch_error(name: &str, error: &std::io::Error) -> String {
    format!("Could not run {name} ({error}). Install FFmpeg and add it to PATH.")
}

#[derive(Clone, Debug)]
pub struct VideoInfo {
    pub path: PathBuf,
    pub width: usize,
    pub height: usize,
    pub fps: f64,
    pub duration: f64,
}

fn parse_rate(text: &str) -> f64 {
    let (top, bottom) = text.split_once('/').unwrap_or((text, "1"));
    match (top.parse::<f64>(), bottom.parse::<f64>()) {
        (Ok(n), Ok(d)) if d > 0.0 => n / d,
        _ => 0.0,
    }
}

pub fn probe_video(path: &Path) -> Result<VideoInfo> {
    let output = tool("ffprobe")
        .args([
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=width,height,avg_frame_rate,r_frame_rate,duration:stream_tags=rotate:stream_side_data=rotation:format=duration",
            "-of",
            "default=noprint_wrappers=1",
        ])
        .arg(path)
        .output()
        .map_err(|error| launch_error("ffprobe", &error))?;
    if !output.status.success() {
        let detail = String::from_utf8_lossy(&output.stderr);
        return Err(format!("ffprobe: {}", detail.trim()));
    }

    let mut width = 0_usize;
    let mut height = 0_usize;
    let mut average = 0.0_f64;
    let mut nominal = 0.0_f64;
    let mut duration = 0.0_f64;
    let mut rotation = 0.0_f64;
    for line in String::from_utf8_lossy(&output.stdout).lines() {
        let Some((key, value)) = line.trim().split_once('=') else {
            continue;
        };
        match key {
            "width" => width = value.parse().unwrap_or(0),
            "height" => height = value.parse().unwrap_or(0),
            "avg_frame_rate" => average = parse_rate(value),
            "r_frame_rate" => nominal = parse_rate(value),
            "duration" if duration <= 0.0 => duration = value.parse().unwrap_or(0.0),
            "rotation" | "TAG:rotate" => rotation = value.parse().unwrap_or(0.0),
            _ => {}
        }
    }
    // FFmpeg auto-rotates while decoding, so portrait phone clips swap sides.
    if (rotation.abs() % 180.0 - 90.0).abs() < 1.0 {
        std::mem::swap(&mut width, &mut height);
    }
    width &= !1;
    height &= !1;
    let fps = if average > 0.0 { average } else { nominal };
    if width < 16 || height < 16 || fps <= 0.0 || duration <= 0.0 {
        return Err("This file has no usable video stream".to_string());
    }
    Ok(VideoInfo {
        path: path.to_path_buf(),
        width,
        height,
        fps,
        duration,
    })
}

fn decode_command(path: &Path, fps: f64, width: usize, height: usize) -> Command {
    let mut command = tool("ffmpeg");
    command
        .args(["-v", "error", "-nostdin", "-i"])
        .arg(path)
        .args(["-map", "0:v:0", "-vf"])
        .arg(format!("fps={fps:.6},scale={width}:{height}"))
        .args(["-f", "rawvideo", "-pix_fmt", "rgb24", "-"])
        .stdout(Stdio::piped())
        .stderr(Stdio::null());
    command
}

/// Streams RGB24 frames and keeps a small forward-only window of them.
struct Decoder {
    child: Child,
    stream: ChildStdout,
    frame_bytes: usize,
    frames: VecDeque<Vec<u8>>,
    first: usize,
    finished: bool,
}

impl Decoder {
    fn open(path: &Path, fps: f64, width: usize, height: usize) -> Result<Self> {
        let mut child = decode_command(path, fps, width, height)
            .spawn()
            .map_err(|error| launch_error("ffmpeg", &error))?;
        let Some(stream) = child.stdout.take() else {
            let _ = child.kill();
            let _ = child.wait();
            return Err("Could not open the decoder pipe".to_string());
        };
        Ok(Self {
            child,
            stream,
            frame_bytes: width * height * 3,
            frames: VecDeque::new(),
            first: 0,
            finished: false,
        })
    }

    fn read_frame(&mut self) -> Result<Option<Vec<u8>>> {
        let mut buffer = vec![0_u8; self.frame_bytes];
        match self.stream.read_exact(&mut buffer) {
            Ok(()) => Ok(Some(buffer)),
            Err(error) if error.kind() == ErrorKind::UnexpectedEof => Ok(None),
            Err(error) => Err(format!("Video decode failed: {error}")),
        }
    }

    /// Window positions of source frames `index` and `index + 1`.
    fn advance(&mut self, index: usize) -> Result<(usize, usize)> {
        while !self.finished && self.first + self.frames.len() < index + 2 {
            match self.read_frame()? {
                Some(frame) => self.frames.push_back(frame),
                None => self.finished = true,
            }
        }
        while self.first < index && self.frames.len() > 1 {
            self.frames.pop_front();
            self.first += 1;
        }
        if self.frames.is_empty() {
            return Err("FFmpeg decoded no frames".to_string());
        }
        let last = self.frames.len() - 1;
        let a = index.saturating_sub(self.first).min(last);
        Ok((a, (a + 1).min(last)))
    }
}

impl Drop for Decoder {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PreviewSpec {
    pub width: usize,
    pub height: usize,
    pub fps: f64,
}

/// Low-resolution proxy, capped at about 1200 frames to bound memory use.
pub fn preview_spec(info: &VideoInfo) -> PreviewSpec {
    let scale = (480.0 / info.width.max(info.height) as f64).min(1.0);
    let even = |value: usize| (((value as f64 * scale).round() as usize) & !1).max(2);
    PreviewSpec {
        width: even(info.width),
        height: even(info.height),
        fps: info.fps.min(30.0).min(1200.0 / info.duration),
    }
}

/// Decodes the proxy. `on_frame` returns false to stop early.
pub fn decode_preview(
    info: &VideoInfo,
    spec: PreviewSpec,
    on_frame: &mut dyn FnMut(Vec<u8>) -> bool,
) -> Result<()> {
    let mut decoder = Decoder::open(&info.path, spec.fps, spec.width, spec.height)?;
    let mut count = 0_usize;
    while let Some(frame) = decoder.read_frame()? {
        count += 1;
        if !on_frame(frame) {
            return Ok(());
        }
    }
    if count == 0 {
        return Err("FFmpeg could not decode any preview frames".to_string());
    }
    Ok(())
}

// -------------------------------------------------------------- beat detection

/// Beat times in seconds, from low-frequency energy onsets.
pub fn detect_beats(path: &Path) -> Result<Vec<f64>> {
    let output = tool("ffmpeg")
        .args(["-v", "error", "-nostdin", "-i"])
        .arg(path)
        .args(["-map", "0:a:0", "-ac", "1", "-ar"])
        .arg(SAMPLE_RATE.to_string())
        .args(["-f", "f32le", "-"])
        .output()
        .map_err(|error| launch_error("ffmpeg", &error))?;
    if !output.status.success() {
        let detail = String::from_utf8_lossy(&output.stderr);
        return Err(format!("Audio import failed: {}", detail.trim()));
    }
    let samples: Vec<f32> = output
        .stdout
        .chunks_exact(4)
        .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        .collect();
    Ok(onset_beats(&samples))
}

fn onset_beats(samples: &[f32]) -> Vec<f64> {
    let smoothing = 1.0 - (-std::f32::consts::TAU * 150.0 / SAMPLE_RATE as f32).exp();
    let mut low = 0.0_f32;
    let energy: Vec<f32> = samples
        .chunks(HOP)
        .map(|chunk| {
            let sum: f32 = chunk
                .iter()
                .map(|&sample| {
                    low += smoothing * (sample - low);
                    low * low
                })
                .sum();
            (1.0 + 1000.0 * sum / chunk.len() as f32).ln()
        })
        .collect();
    let flux: Vec<f32> = std::iter::once(0.0)
        .chain(energy.windows(2).map(|w| (w[1] - w[0]).max(0.0)))
        .collect();

    let seconds = HOP as f64 / f64::from(SAMPLE_RATE);
    let mut beats: Vec<f64> = Vec::new();
    for (i, &value) in flux.iter().enumerate() {
        let local = &flux[i.saturating_sub(43)..(i + 44).min(flux.len())];
        let mean = local.iter().sum::<f32>() / local.len() as f32;
        let variance =
            local.iter().map(|v| (v - mean).powi(2)).sum::<f32>() / local.len() as f32;
        let near = &flux[i.saturating_sub(5)..(i + 6).min(flux.len())];
        let time = i as f64 * seconds;
        let strong = value > 0.05 && value > mean + 1.5 * variance.sqrt();
        let peak = near.iter().all(|&v| v <= value);
        let spaced = beats.last().map_or(true, |&last| time - last >= 0.25);
        if strong && peak && spaced {
            beats.push(time);
        }
    }
    beats
}

// ---------------------------------------------------------------- optical flow

struct Plane {
    width: usize,
    height: usize,
    pixels: Vec<u8>,
}

impl Plane {
    fn luma(rgb: &[u8], width: usize, height: usize) -> Self {
        let pixels = rgb
            .chunks_exact(3)
            .map(|p| {
                let sum = u32::from(p[0]) * 77 + u32::from(p[1]) * 150 + u32::from(p[2]) * 29;
                (sum >> 8) as u8
            })
            .collect();
        Self {
            width,
            height,
            pixels,
        }
    }

    fn half(&self) -> Self {
        let width = (self.width / 2).max(1);
        let height = (self.height / 2).max(1);
        let mut pixels = Vec::with_capacity(width * height);
        for y in 0..height {
            for x in 0..width {
                let (x0, y0) = ((x * 2) as isize, (y * 2) as isize);
                let sum = u16::from(self.at(x0, y0))
                    + u16::from(self.at(x0 + 1, y0))
                    + u16::from(self.at(x0, y0 + 1))
                    + u16::from(self.at(x0 + 1, y0 + 1));
                pixels.push((sum / 4) as u8);
            }
        }
        Self {
            width,
            height,
            pixels,
        }
    }

    fn at(&self, x: isize, y: isize) -> u8 {
        let x = x.clamp(0, self.width as isize - 1) as usize;
        let y = y.clamp(0, self.height as isize - 1) as usize;
        self.pixels[y * self.width + x]
    }
}

/// Level 0 is half resolution; each further level halves again.
fn pyramid(rgb: &[u8], width: usize, height: usize) -> Vec<Plane> {
    let mut levels = vec![Plane::luma(rgb, width, height).half()];
    while levels.len() < LEVELS {
        let next = levels[levels.len() - 1].half();
        levels.push(next);
    }
    levels
}

struct GridSample {
    index: [usize; 4],
    weight: [f32; 4],
}

impl GridSample {
    fn scalar(&self, values: &[f32]) -> f32 {
        self.index
            .iter()
            .zip(&self.weight)
            .map(|(&i, &w)| values[i] * w)
            .sum()
    }
}

struct Field {
    cols: usize,
    rows: usize,
    vectors: Vec<[f32; 2]>,
}

impl Field {
    fn get(&self, col: usize, row: usize) -> [f32; 2] {
        self.vectors[row.min(self.rows - 1) * self.cols + col.min(self.cols - 1)]
    }

    /// Bilinear weights for a full-resolution pixel position.
    fn sample(&self, x: f32, y: f32) -> GridSample {
        let span = (BLOCK * 2) as f32;
        let gx = ((x + 0.5) / span - 0.5).clamp(0.0, (self.cols - 1) as f32);
        let gy = ((y + 0.5) / span - 0.5).clamp(0.0, (self.rows - 1) as f32);
        let (x0, y0) = (gx as usize, gy as usize);
        let x1 = (x0 + 1).min(self.cols - 1);
        let y1 = (y0 + 1).min(self.rows - 1);
        let (fx, fy) = (gx - x0 as f32, gy - y0 as f32);
        GridSample {
            index: [
                y0 * self.cols + x0,
                y0 * self.cols + x1,
                y1 * self.cols + x0,
                y1 * self.cols + x1,
            ],
            weight: [
                (1.0 - fx) * (1.0 - fy),
                fx * (1.0 - fy),
                (1.0 - fx) * fy,
                fx * fy,
            ],
        }
    }

    /// Interpolated motion vector in full-resolution pixels.
    fn vector(&self, at: &GridSample) -> [f32; 2] {
        let mut result = [0.0_f32; 2];
        for (&i, &w) in at.index.iter().zip(&at.weight) {
            result[0] += self.vectors[i][0] * w * 2.0;
            result[1] += self.vectors[i][1] * w * 2.0;
        }
        result
    }
}

fn block_mean(plane: &Plane, origin: (isize, isize)) -> i32 {
    let mut sum = 0_i32;
    for y in 0..BLOCK as isize {
        for x in 0..BLOCK as isize {
            sum += i32::from(plane.at(origin.0 + x, origin.1 + y));
        }
    }
    sum / (BLOCK * BLOCK) as i32
}

/// Mean absolute difference, or a ZNCC cost when brightness has shifted.
fn block_cost(
    from: &Plane,
    to: &Plane,
    origin: (isize, isize),
    vector: (isize, isize),
    normalised: bool,
) -> f32 {
    let (mut sad, mut sum_a, mut sum_b) = (0_i64, 0_i64, 0_i64);
    let (mut square_a, mut square_b, mut product) = (0_i64, 0_i64, 0_i64);
    for y in 0..BLOCK as isize {
        for x in 0..BLOCK as isize {
            let a = i64::from(from.at(origin.0 + x, origin.1 + y));
            let b = i64::from(to.at(origin.0 + x + vector.0, origin.1 + y + vector.1));
            sad += (a - b).abs();
            sum_a += a;
            sum_b += b;
            square_a += a * a;
            square_b += b * b;
            product += a * b;
        }
    }
    let count = (BLOCK * BLOCK) as i64;
    let difference = sad as f32 / count as f32;
    if !normalised {
        return difference;
    }
    let variance_a = count * square_a - sum_a * sum_a;
    let variance_b = count * square_b - sum_b * sum_b;
    if variance_a < count * count {
        return difference;
    }
    if variance_b < count * count {
        return 64.0;
    }
    let covariance = count * product - sum_a * sum_b;
    let zncc = covariance as f64 / (variance_a as f64 * variance_b as f64).sqrt();
    ((1.0 - zncc) * 64.0) as f32
}

fn search_block(
    from: &Plane,
    to: &Plane,
    origin: (isize, isize),
    predictor: (isize, isize),
    lambda: f32,
) -> ((isize, isize), f32) {
    const LARGE: [(isize, isize); 8] = [
        (2, 0),
        (-2, 0),
        (0, 2),
        (0, -2),
        (1, 1),
        (1, -1),
        (-1, 1),
        (-1, -1),
    ];
    const SMALL: [(isize, isize); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];

    let normalised = (block_mean(from, origin) - block_mean(to, origin)).abs() > 10;
    let score = |vector: (isize, isize)| {
        let data = block_cost(from, to, origin, vector, normalised);
        let spread = (vector.0 - predictor.0).abs() + (vector.1 - predictor.1).abs();
        (data + lambda * spread as f32, data)
    };
    let consider = |vector: (isize, isize), best: &mut (f32, f32, (isize, isize))| {
        let (total, data) = score(vector);
        if total < best.0 {
            *best = (total, data, vector);
        }
    };

    let (total, data) = score((0, 0));
    let mut best = (total, data, (0, 0));
    consider(predictor, &mut best);
    for _ in 0..16 {
        let centre = best.2;
        for (dx, dy) in LARGE {
            consider((centre.0 + dx, centre.1 + dy), &mut best);
        }
        if best.2 == centre {
            break;
        }
    }
    let centre = best.2;
    for (dx, dy) in SMALL {
        consider((centre.0 + dx, centre.1 + dy), &mut best);
    }
    (best.2, best.1)
}

fn median_filter(field: &Field) -> Field {
    let mut vectors = Vec::with_capacity(field.vectors.len());
    for row in 0..field.rows {
        for col in 0..field.cols {
            let mut xs = [0.0_f32; 9];
            let mut ys = [0.0_f32; 9];
            for (slot, (x, y)) in xs.iter_mut().zip(ys.iter_mut()).enumerate() {
                let v = field.get(
                    (col + slot % 3).saturating_sub(1),
                    (row + slot / 3).saturating_sub(1),
                );
                *x = v[0];
                *y = v[1];
            }
            xs.sort_by(f32::total_cmp);
            ys.sort_by(f32::total_cmp);
            vectors.push([xs[4], ys[4]]);
        }
    }
    Field {
        cols: field.cols,
        rows: field.rows,
        vectors,
    }
}

/// Coarse-to-fine diamond search: base-level field and mean match residual.
fn estimate(from: &[Plane], to: &[Plane], smoothness: f32) -> (Field, f32) {
    let lambda = 0.15 + 0.85 * smoothness;
    let mut field = Field {
        cols: 1,
        rows: 1,
        vectors: vec![[0.0, 0.0]],
    };
    let mut residual = 0.0_f32;
    for (a, b) in from.iter().zip(to).rev() {
        let cols = a.width.div_ceil(BLOCK);
        let rows = a.height.div_ceil(BLOCK);
        let mut vectors = Vec::with_capacity(cols * rows);
        let mut total = 0.0_f32;
        for row in 0..rows {
            for col in 0..cols {
                let coarse = field.get(col / 2, row / 2);
                let predictor = (
                    (coarse[0] * 2.0).round() as isize,
                    (coarse[1] * 2.0).round() as isize,
                );
                let origin = ((col * BLOCK) as isize, (row * BLOCK) as isize);
                let (vector, cost) = search_block(a, b, origin, predictor, lambda);
                vectors.push([vector.0 as f32, vector.1 as f32]);
                total += cost;
            }
        }
        residual = total / (cols * rows) as f32;
        field = Field {
            cols,
            rows,
            vectors,
        };
    }
    for _ in 0..(smoothness * 3.0).round() as usize {
        field = median_filter(&field);
    }
    (field, residual)
}

/// 1.0 where forward and backward vectors disagree (occluded content).
fn occlusion(primary: &Field, reverse: &Field) -> Vec<f32> {
    let half = BLOCK as f32 / 2.0;
    let mut mask = Vec::with_capacity(primary.vectors.len());
    for row in 0..primary.rows {
        for col in 0..primary.cols {
            let v = primary.get(col, row);
            let x = ((col * BLOCK) as f32 + half + v[0]).max(0.0) as usize / BLOCK;
            let y = ((row * BLOCK) as f32 + half + v[1]).max(0.0) as usize / BLOCK;
            let r = reverse.get(x, y);
            let error = (v[0] + r[0]).hypot(v[1] + r[1]);
            mask.push(if error > 1.5 { 1.0 } else { 0.0 });
        }
    }
    mask
}

fn histogram(plane: &Plane) -> [f32; 32] {
    let mut bins = [0.0_f32; 32];
    let weight = 1.0 / plane.pixels.len() as f32;
    for &pixel in &plane.pixels {
        bins[usize::from(pixel >> 3)] += weight;
    }
    bins
}

struct PairFlow {
    forward: Field,
    backward: Field,
    hidden_a: Vec<f32>,
    hidden_b: Vec<f32>,
    cut: bool,
}

fn analyse(
    a: &[u8],
    b: &[u8],
    width: usize,
    height: usize,
    settings: &RenderSettings,
) -> PairFlow {
    let first = pyramid(a, width, height);
    let second = pyramid(b, width, height);
    let smoothness = settings.smoothness;
    let ((forward, residual), (backward, _)) = thread::scope(|scope| {
        let reverse = scope.spawn(|| estimate(&second, &first, smoothness));
        let forward = estimate(&first, &second, smoothness);
        let backward = reverse
            .join()
            .unwrap_or_else(|panic| std::panic::resume_unwind(panic));
        (forward, backward)
    });
    let shift = histogram(&first[0])
        .iter()
        .zip(histogram(&second[0]))
        .map(|(x, y)| (x - y).abs())
        .sum::<f32>()
        * 0.5;
    let score = 0.5 * shift + 0.5 * (residual / 48.0).min(1.0);
    PairFlow {
        hidden_a: occlusion(&forward, &backward),
        hidden_b: occlusion(&backward, &forward),
        cut: score > 1.0 - 0.8 * settings.cut_sensitivity,
        forward,
        backward,
    }
}

// ------------------------------------------------------------- frame synthesis

fn bilinear(rgb: &[u8], width: usize, height: usize, x: f32, y: f32) -> [f32; 3] {
    let x = x.clamp(0.0, (width - 1) as f32);
    let y = y.clamp(0.0, (height - 1) as f32);
    let (x0, y0) = (x as usize, y as usize);
    let x1 = (x0 + 1).min(width - 1);
    let y1 = (y0 + 1).min(height - 1);
    let (fx, fy) = (x - x0 as f32, y - y0 as f32);
    let top_left = (y0 * width + x0) * 3;
    let top_right = (y0 * width + x1) * 3;
    let bottom_left = (y1 * width + x0) * 3;
    let bottom_right = (y1 * width + x1) * 3;
    let mut result = [0.0_f32; 3];
    for (c, value) in result.iter_mut().enumerate() {
        let top = f32::from(rgb[top_left + c]) * (1.0 - fx) + f32::from(rgb[top_right + c]) * fx;
        let bottom = f32::from(rgb[bottom_left + c]) * (1.0 - fx)
            + f32::from(rgb[bottom_right + c]) * fx;
        *value = top * (1.0 - fy) + bottom * fy;
    }
    result
}

fn synthesize(
    a: &[u8],
    b: &[u8],
    width: usize,
    height: usize,
    flow: &PairFlow,
    t: f32,
    out: &mut [u8],
) {
    if flow.cut || t < 0.001 || t > 0.999 {
        out.copy_from_slice(if t < 0.5 { a } else { b });
        return;
    }
    let workers = thread::available_parallelism().map_or(1, |count| count.get());
    let band_rows = height.div_ceil(workers).max(1);
    thread::scope(|scope| {
        for (band, chunk) in out.chunks_mut(band_rows * width * 3).enumerate() {
            scope.spawn(move || {
                for (row, line) in chunk.chunks_mut(width * 3).enumerate() {
                    let y = (band * band_rows + row) as f32;
                    for (column, pixel) in line.chunks_mut(3).enumerate() {
                        let x = column as f32;
                        let here = flow.forward.sample(x, y);
                        let f = flow.forward.vector(&here);
                        let g = flow.backward.vector(&here);
                        let vx = (1.0 - t) * f[0] - t * g[0];
                        let vy = (1.0 - t) * f[1] - t * g[1];
                        let (ax, ay) = (x - t * vx, y - t * vy);
                        let (bx, by) = (x + (1.0 - t) * vx, y + (1.0 - t) * vy);

                        let hidden_a = flow.forward.sample(ax, ay).scalar(&flow.hidden_a);
                        let hidden_b = flow.backward.sample(bx, by).scalar(&flow.hidden_b);
                        let mut wa = (1.0 - t) * (1.0 - 0.9 * hidden_b);
                        let mut wb = t * (1.0 - 0.9 * hidden_a);
                        let sum = wa + wb;
                        if sum > 0.0001 {
                            wa /= sum;
                            wb /= sum;
                        } else {
                            wa = 1.0 - t;
                            wb = t;
                        }

                        let first = bilinear(a, width, height, ax, ay);
                        let second = bilinear(b, width, height, bx, by);
                        for (c, value) in pixel.iter_mut().enumerate() {
                            *value = (first[c] * wa + second[c] * wb).round() as u8;
                        }
                    }
                }
            });
        }
    });
}

// ---------------------------------------------------------------------- export

#[derive(Clone, Copy, Debug)]
pub struct RenderSettings {
    /// 0.0 to 1.0
    pub smoothness: f32,
    /// Degrees, 0 to 360.
    pub shutter_angle: f32,
    /// 0.0 to 1.0
    pub cut_sensitivity: f32,
    pub target_fps: u32,
}

#[derive(Clone, Debug)]
pub struct RenderJob {
    pub video: VideoInfo,
    pub audio: Option<PathBuf>,
    pub output: PathBuf,
    pub curve: SpeedCurve,
    pub settings: RenderSettings,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Encoder {
    Nvenc,
    X264,
}

impl Encoder {
    pub fn name(self) -> &'static str {
        match self {
            Self::Nvenc => "h264_nvenc",
            Self::X264 => "libx264",
        }
    }

    fn args(self) -> &'static [&'static str] {
        match self {
            Self::Nvenc => &[
                "-c:v",
                "h264_nvenc",
                "-preset",
                "p5",
                "-rc",
                "vbr",
                "-cq",
                "19",
                "-b:v",
                "0",
            ],
            Self::X264 => &["-c:v", "libx264", "-preset", "medium", "-crf", "18"],
        }
    }
}

/// Probes NVENC with a 256x256 test encode, falling back to libx264.
pub fn select_encoder() -> Encoder {
    let available = tool("ffmpeg")
        .args([
            "-v",
            "error",
            "-nostdin",
            "-f",
            "lavfi",
            "-i",
            "color=c=black:s=256x256:d=0.1",
            "-frames:v",
            "1",
            "-c:v",
            "h264_nvenc",
            "-f",
            "null",
            "-",
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|status| status.success());
    if available {
        Encoder::Nvenc
    } else {
        Encoder::X264
    }
}

fn partial_path(output: &Path) -> PathBuf {
    output.with_extension("partial.mp4")
}

fn reject_overwrite(job: &RenderJob) -> Result<()> {
    let partial = partial_path(&job.output);
    let targets = [&job.output, &partial];
    for target in targets.into_iter().filter_map(|p| p.canonicalize().ok()) {
        let inputs = std::iter::once(&job.video.path).chain(job.audio.as_ref());
        for input in inputs {
            if input.canonicalize().is_ok_and(|source| source == target) {
                return Err("The output file must differ from the imported media".to_string());
            }
        }
    }
    Ok(())
}

pub fn render(
    job: &RenderJob,
    cancel: &AtomicBool,
    progress: &mut dyn FnMut(f32),
) -> Result<Encoder> {
    reject_overwrite(job)?;
    let encoder = select_encoder();
    match encode(job, encoder, cancel, progress) {
        Ok(()) => Ok(encoder),
        Err(error) if encoder == Encoder::Nvenc && error != CANCELLED => {
            encode(job, Encoder::X264, cancel, progress).map(|()| Encoder::X264)
        }
        Err(error) => Err(error),
    }
}

fn encode(
    job: &RenderJob,
    encoder: Encoder,
    cancel: &AtomicBool,
    progress: &mut dyn FnMut(f32),
) -> Result<()> {
    let video = &job.video;
    let map = TimeMap::new(&job.curve, video.duration);
    let fps = f64::from(job.settings.target_fps);
    let total = (map.output_duration() * fps).round().max(1.0) as usize;
    let mut decoder = Decoder::open(&video.path, video.fps, video.width, video.height)?;
    let partial = partial_path(&job.output);

    let mut command = tool("ffmpeg");
    command
        .args(["-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s"])
        .arg(format!("{}x{}", video.width, video.height))
        .arg("-r")
        .arg(job.settings.target_fps.to_string())
        .args(["-i", "-"]);
    if let Some(audio) = &job.audio {
        command
            .arg("-i")
            .arg(audio)
            .args(["-map", "0:v:0", "-map", "1:a:0", "-c:a", "aac", "-b:a", "192k"]);
    }
    command
        .args(encoder.args())
        .args(["-pix_fmt", "yuv420p", "-movflags", "+faststart", "-t"])
        .arg(format!("{:.6}", (total as f64 + 0.5) / fps))
        .arg(&partial)
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::piped());

    let mut child = command
        .spawn()
        .map_err(|error| launch_error("ffmpeg", &error))?;
    let (Some(mut sink), Some(mut errors)) = (child.stdin.take(), child.stderr.take()) else {
        let _ = child.kill();
        let _ = child.wait();
        return Err("Could not open the encoder pipes".to_string());
    };
    let log = thread::spawn(move || {
        let mut bytes = Vec::new();
        let _ = errors.read_to_end(&mut bytes);
        String::from_utf8_lossy(&bytes).into_owned()
    });

    let outcome = write_frames(&mut sink, &mut decoder, job, &map, total, cancel, progress);
    drop(sink);
    if outcome.is_err() {
        let _ = child.kill();
    }
    let status = child.wait();
    let detail = log.join().unwrap_or_default();

    if cancel.load(Ordering::Relaxed) {
        let _ = std::fs::remove_file(&partial);
        return Err(CANCELLED.to_string());
    }
    if outcome.is_ok() && status.is_ok_and(|s| s.success()) {
        return std::fs::rename(&partial, &job.output)
            .map_err(|error| format!("Could not save the export: {error}"));
    }
    let _ = std::fs::remove_file(&partial);
    let detail = detail.trim();
    Err(match outcome {
        Err(error) if detail.is_empty() => error,
        _ if detail.is_empty() => "The FFmpeg encoder failed".to_string(),
        _ => format!("FFmpeg: {detail}"),
    })
}

fn write_frames(
    sink: &mut impl Write,
    decoder: &mut Decoder,
    job: &RenderJob,
    map: &TimeMap,
    total: usize,
    cancel: &AtomicBool,
    progress: &mut dyn FnMut(f32),
) -> Result<()> {
    let video = &job.video;
    let settings = &job.settings;
    let fps = f64::from(settings.target_fps);
    let exposure = f64::from(settings.shutter_angle) / 360.0 / fps;
    let bytes = video.width * video.height * 3;
    let mut flow: Option<(usize, PairFlow)> = None;
    let mut sum = vec![0_u32; bytes];
    let mut sample = vec![0_u8; bytes];
    let mut frame = vec![0_u8; bytes];

    for number in 0..total {
        if cancel.load(Ordering::Relaxed) {
            return Err(CANCELLED.to_string());
        }
        let start = map.source_at(number as f64 / fps);
        let end = map.source_at(number as f64 / fps + exposure);
        let count = if settings.shutter_angle < 1.0 {
            1
        } else {
            (((end - start) * video.fps * 4.0).ceil() as usize).clamp(4, 16)
        };
        sum.fill(0);
        for step in 0..count {
            let position = (start + (end - start) * step as f64 / count as f64) * video.fps;
            let index = position.floor() as usize;
            let (a, b) = decoder.advance(index)?;
            let first = &decoder.frames[a];
            let second = &decoder.frames[b];
            if flow.as_ref().is_some_and(|(cached, _)| *cached != index) {
                flow = None;
            }
            let (_, pair) = flow.get_or_insert_with(|| {
                let pair = analyse(first, second, video.width, video.height, settings);
                (index, pair)
            });
            let t = (position - index as f64) as f32;
            synthesize(first, second, video.width, video.height, pair, t, &mut sample);
            for (slot, &value) in sum.iter_mut().zip(&sample) {
                *slot += u32::from(value);
            }
        }
        let divisor = count as u32;
        for (pixel, &value) in frame.iter_mut().zip(&sum) {
            *pixel = ((value + divisor / 2) / divisor) as u8;
        }
        sink.write_all(&frame)
            .map_err(|error| format!("The encoder stopped: {error}"))?;
        progress((number + 1) as f32 / total as f32);
    }
    Ok(())
}
'@

# ---------------------------------------------------------------------------
# aero-velocity-app
# ---------------------------------------------------------------------------
Write-ProjectFile 'crates/aero-velocity-app/src/main.rs' @'
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use eframe::egui::{
    self, Align, Align2, Color32, FontId, Key, Layout, Margin, Modifiers, PointerButton, Pos2,
    Rect, RichText, Sense, Shape, Stroke, Vec2,
};
use flow_core::{
    Encoder, Handle, Interpolation, Keyframe, PreviewSpec, RenderJob, RenderSettings, SpeedCurve,
    TimeMap, VideoInfo,
};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::Arc;
use std::thread;

const CANVAS: Color32 = Color32::from_rgb(0x0B, 0x0B, 0x0E);
const PANEL: Color32 = Color32::from_rgb(0x14, 0x14, 0x19);
const BORDER: Color32 = Color32::from_rgb(0x26, 0x26, 0x30);
const CONTROL: Color32 = Color32::from_rgb(0x1E, 0x1E, 0x26);
const RUBY: Color32 = Color32::from_rgb(0xE1, 0x1D, 0x48);
const RUBY_HOVER: Color32 = Color32::from_rgb(0xF4, 0x3F, 0x5E);
// #E11D48 at 20% alpha, premultiplied.
const GLOW: Color32 = Color32::from_rgba_premultiplied(45, 6, 14, 51);
const AMBER: Color32 = Color32::from_rgb(0xF5, 0x9E, 0x0B);
const YELLOW: Color32 = Color32::from_rgb(0xFA, 0xCC, 0x15);
const MUTED: Color32 = Color32::from_rgb(0xA1, 0xA1, 0xAA);

const RULER: f32 = 18.0;
const HIT: f32 = 9.0;
const TRANSPORT: f32 = 40.0;
const VIDEO_TYPES: &[&str] = &["mp4", "mov", "mkv", "avi", "webm", "m4v"];
const AUDIO_TYPES: &[&str] = &["mp3", "wav", "m4a", "aac", "flac", "ogg"];

struct Clip {
    info: VideoInfo,
    spec: PreviewSpec,
    frames: Vec<Vec<u8>>,
    incoming: Option<Receiver<Result<Vec<u8>, String>>>,
}

struct Music {
    path: PathBuf,
    beats: Vec<f64>,
}

enum ExportEvent {
    Progress(f32),
    Finished(Result<Encoder, String>),
}

struct Export {
    cancel: Arc<AtomicBool>,
    events: Receiver<ExportEvent>,
}

#[derive(Clone, Copy)]
enum Drag {
    Key {
        index: usize,
        time: f64,
        speed: f64,
        origin: Pos2,
    },
    InHandle(usize),
    OutHandle(usize),
    Playhead,
    Pan,
}

/// Mapping between graph coordinates and screen pixels.
#[derive(Clone, Copy)]
struct Plot {
    area: Rect,
    start: f64,
    span: f64,
    top: f64,
}

impl Plot {
    fn point(self, time: f64, speed: f64) -> Pos2 {
        Pos2::new(
            self.area.left() + ((time - self.start) / self.span) as f32 * self.area.width(),
            self.area.bottom() - (speed / self.top) as f32 * self.area.height(),
        )
    }

    fn seconds(self, pixels: f32) -> f64 {
        f64::from(pixels / self.area.width()) * self.span
    }

    fn time(self, x: f32) -> f64 {
        self.start + self.seconds(x - self.area.left())
    }

    fn speed(self, y: f32) -> f64 {
        f64::from((self.area.bottom() - y) / self.area.height()) * self.top
    }
}

struct App {
    clip: Option<Clip>,
    music: Option<Music>,
    music_task: Option<Receiver<Result<Music, String>>>,
    export: Option<Export>,
    progress: f32,
    status: String,
    curve: SpeedCurve,
    map: TimeMap,
    custom_output: Option<PathBuf>,
    smoothness: f32,
    shutter: f32,
    cut_sensitivity: f32,
    target_fps: u32,
    playhead: f64,
    playing: bool,
    looping: bool,
    timecode_text: Option<String>,
    focus_timecode: bool,
    selected: Option<usize>,
    new_interpolation: Interpolation,
    snap: bool,
    view_start: f64,
    view_span: f64,
    view_top: f64,
    drag: Option<Drag>,
    texture: Option<egui::TextureHandle>,
    shown_frame: Option<usize>,
}

impl App {
    fn new(ctx: &egui::Context) -> Self {
        apply_theme(ctx);
        let curve = SpeedCurve::constant(100.0);
        let map = TimeMap::new(&curve, 0.0);
        Self {
            clip: None,
            music: None,
            music_task: None,
            export: None,
            progress: 0.0,
            status: "Ready".to_string(),
            curve,
            map,
            custom_output: None,
            smoothness: 60.0,
            shutter: 180.0,
            cut_sensitivity: 50.0,
            target_fps: 60,
            playhead: 0.0,
            playing: false,
            looping: false,
            timecode_text: None,
            focus_timecode: false,
            selected: None,
            new_interpolation: Interpolation::Bezier,
            snap: true,
            view_start: 0.0,
            view_span: 10.2,
            view_top: 400.0,
            drag: None,
            texture: None,
            shown_frame: None,
        }
    }

    // ---------------------------------------------------------------- timeline

    fn length(&self) -> f64 {
        let duration = self.map.output_duration();
        if duration > 0.0 {
            duration
        } else {
            10.0
        }
    }

    fn last_frame(&self) -> f64 {
        (self.length() - 1.0 / f64::from(self.target_fps)).max(0.0)
    }

    fn seek(&mut self, time: f64) {
        self.playhead = time.max(0.0).min(self.last_frame());
    }

    fn step(&mut self, delta: f64) {
        self.playing = false;
        let fps = f64::from(self.target_fps);
        let frame = (self.playhead * fps + 0.000_001).floor() + delta;
        self.seek(frame / fps);
    }

    fn toggle_play(&mut self) {
        if !self.playing && self.playhead >= self.last_frame() - 0.000_001 {
            self.playhead = 0.0;
        }
        self.playing = !self.playing;
    }

    fn advance_playback(&mut self, ctx: &egui::Context) {
        if !self.playing {
            return;
        }
        self.playhead += f64::from(ctx.input(|input| input.stable_dt).min(0.1));
        let length = self.length();
        if self.playhead >= length {
            if self.looping {
                self.playhead %= length;
            } else {
                self.playhead = self.last_frame();
                self.playing = false;
            }
        }
        ctx.request_repaint();
    }

    fn fit_view(&mut self) {
        self.view_start = 0.0;
        self.view_span = self.length() * 1.02;
    }

    fn zoom(&mut self, factor: f64, anchor: f64) {
        let widest = (self.length() * 2.0).max(1.0);
        let span = (self.view_span * factor).max(0.25).min(widest);
        let ratio = (anchor - self.view_start) / self.view_span;
        self.view_start = (anchor - ratio * span).max(0.0);
        self.view_span = span;
    }

    fn curve_changed(&mut self) {
        let duration = self.clip.as_ref().map_or(0.0, |clip| clip.info.duration);
        self.map = TimeMap::new(&self.curve, duration);
        let last = self.last_frame();
        self.playhead = self.playhead.min(last);
    }

    fn set_curve(&mut self, curve: SpeedCurve) {
        self.curve = curve;
        self.selected = None;
        self.drag = None;
        self.curve_changed();
        self.fit_view();
    }

    fn remove_selected(&mut self) {
        if let Some(index) = self.selected.take() {
            if self.curve.remove(index) {
                self.drag = None;
                self.curve_changed();
            }
        }
    }

    // ------------------------------------------------------------------- media

    fn import(&mut self, ctx: &egui::Context, path: PathBuf) {
        if has_extension(&path, AUDIO_TYPES) {
            self.load_music(ctx, path);
        } else {
            self.load_video(ctx, &path);
        }
    }

    fn load_video(&mut self, ctx: &egui::Context, path: &Path) {
        let info = match flow_core::probe_video(path) {
            Ok(info) => info,
            Err(error) => {
                self.status = error;
                return;
            }
        };
        let spec = flow_core::preview_spec(&info);
        let (sender, incoming) = mpsc::channel();
        let source = info.clone();
        let repaint = ctx.clone();
        thread::spawn(move || {
            let result = flow_core::decode_preview(&source, spec, &mut |frame| {
                repaint.request_repaint();
                sender.send(Ok(frame)).is_ok()
            });
            if let Err(error) = result {
                let _ = sender.send(Err(error));
                repaint.request_repaint();
            }
        });
        self.status = format!("Loaded {}", file_label(path));
        self.clip = Some(Clip {
            info,
            spec,
            frames: Vec::new(),
            incoming: Some(incoming),
        });
        self.custom_output = None;
        self.texture = None;
        self.shown_frame = None;
        self.playhead = 0.0;
        self.playing = false;
        self.curve_changed();
        self.fit_view();
    }

    fn load_music(&mut self, ctx: &egui::Context, path: PathBuf) {
        let (sender, receiver) = mpsc::channel();
        let repaint = ctx.clone();
        self.status = format!("Detecting beats in {}", file_label(&path));
        thread::spawn(move || {
            let result = flow_core::detect_beats(&path).map(|beats| Music { path, beats });
            let _ = sender.send(result);
            repaint.request_repaint();
        });
        self.music_task = Some(receiver);
    }

    fn output_path(&self) -> Option<PathBuf> {
        self.custom_output.clone().or_else(|| {
            let path = &self.clip.as_ref()?.info.path;
            let stem = path.file_stem()?.to_string_lossy();
            Some(path.with_file_name(format!("{stem}_velocity.mp4")))
        })
    }

    fn start_export(&mut self, ctx: &egui::Context) {
        let (Some(clip), Some(output)) = (&self.clip, self.output_path()) else {
            return;
        };
        let job = RenderJob {
            video: clip.info.clone(),
            audio: self.music.as_ref().map(|music| music.path.clone()),
            output,
            curve: self.curve.clone(),
            settings: RenderSettings {
                smoothness: self.smoothness / 100.0,
                shutter_angle: self.shutter,
                cut_sensitivity: self.cut_sensitivity / 100.0,
                target_fps: self.target_fps,
            },
        };
        let cancel = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&cancel);
        let repaint = ctx.clone();
        let (sender, events) = mpsc::channel();
        thread::spawn(move || {
            let result = flow_core::render(&job, &flag, &mut |value| {
                let _ = sender.send(ExportEvent::Progress(value));
                repaint.request_repaint();
            });
            let _ = sender.send(ExportEvent::Finished(result));
            repaint.request_repaint();
        });
        self.progress = 0.0;
        self.status = "Exporting...".to_string();
        self.export = Some(Export { cancel, events });
    }

    fn poll(&mut self) {
        if let Some(clip) = &mut self.clip {
            let mut closed = false;
            if let Some(incoming) = &clip.incoming {
                loop {
                    match incoming.try_recv() {
                        Ok(Ok(frame)) => clip.frames.push(frame),
                        Ok(Err(error)) => self.status = error,
                        Err(TryRecvError::Empty) => break,
                        Err(TryRecvError::Disconnected) => {
                            closed = true;
                            break;
                        }
                    }
                }
            }
            if closed {
                clip.incoming = None;
            }
        }

        match self.music_task.as_ref().map(Receiver::try_recv) {
            Some(Ok(Ok(music))) => {
                self.status = format!("{} beats detected", music.beats.len());
                self.music = Some(music);
                self.music_task = None;
            }
            Some(Ok(Err(error))) => {
                self.status = error;
                self.music_task = None;
            }
            Some(Err(TryRecvError::Disconnected)) => self.music_task = None,
            Some(Err(TryRecvError::Empty)) | None => {}
        }

        let mut result = None;
        if let Some(export) = &self.export {
            loop {
                match export.events.try_recv() {
                    Ok(ExportEvent::Progress(value)) => self.progress = value,
                    Ok(ExportEvent::Finished(outcome)) => result = Some(outcome),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => {
                        if result.is_none() {
                            result = Some(Err("The export thread stopped".to_string()));
                        }
                        break;
                    }
                }
            }
        }
        if let Some(outcome) = result {
            self.export = None;
            self.status = match outcome {
                Ok(encoder) => format!("Export finished ({})", encoder.name()),
                Err(error) => error,
            };
        }
    }

    fn handle_input(&mut self, ctx: &egui::Context) {
        let dropped: Vec<PathBuf> = ctx.input(|input| {
            input
                .raw
                .dropped_files
                .iter()
                .filter_map(|file| file.path.clone())
                .collect()
        });
        for path in dropped {
            self.import(ctx, path);
        }
        if ctx.wants_keyboard_input() {
            return;
        }
        if ctx.input_mut(|input| input.consume_key(Modifiers::NONE, Key::Space)) {
            self.toggle_play();
        }
        if ctx.input(|input| input.key_pressed(Key::Delete)) {
            self.remove_selected();
        }
    }

    // ------------------------------------------------------------------ header

    fn header(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        ui.horizontal_centered(|ui| {
            ui.label(RichText::new("AERO").strong().size(17.0).color(RUBY));
            ui.label(
                RichText::new("VELOCITY")
                    .strong()
                    .size(17.0)
                    .color(Color32::WHITE),
            );
            ui.add_space(10.0);
            if ui.button("Import Video").clicked() {
                let dialog = rfd::FileDialog::new().add_filter("Video", VIDEO_TYPES);
                if let Some(path) = dialog.pick_file() {
                    self.load_video(ctx, &path);
                }
            }
            if ui.button("Import Audio").clicked() {
                let dialog = rfd::FileDialog::new().add_filter("Audio", AUDIO_TYPES);
                if let Some(path) = dialog.pick_file() {
                    self.load_music(ctx, path);
                }
            }
            if let Some(clip) = &self.clip {
                let text = format!(
                    "{}  {}x{}  {:.2} fps",
                    file_label(&clip.info.path),
                    clip.info.width,
                    clip.info.height,
                    clip.info.fps
                );
                pill(ui, &text, Color32::WHITE);
            }
            if let Some(music) = &self.music {
                let text = format!("{}  {} beats", file_label(&music.path), music.beats.len());
                pill(ui, &text, AMBER);
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let label = egui::Label::new(RichText::new(self.status.as_str()).color(MUTED));
                let _ = ui
                    .add(label.truncate())
                    .on_hover_text(self.status.as_str());
            });
        });
    }

    // --------------------------------------------------------------- inspector

    fn inspector(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            card(ui, "Presets & Curve Mode", |ui| self.presets(ui));
            card(ui, "Optical Flow Engine", |ui| self.engine(ui));
            card(ui, "Export", |ui| self.export_card(ui, ctx));
        });
    }

    fn presets(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            if ui.button("Constant 25%").clicked() {
                self.set_curve(SpeedCurve::constant(25.0));
            }
            if ui.button("Beat Drop Ramp").clicked() {
                let curve = self.beat_drop_ramp();
                self.set_curve(curve);
            }
            if ui.button("Smooth 120fps").clicked() {
                self.target_fps = 120;
                self.smoothness = 80.0;
                self.shutter = 180.0;
            }
            if ui.button("Reset 100%").clicked() {
                self.set_curve(SpeedCurve::constant(100.0));
            }
        });
    }

    /// Slow motion with a sharp speed spike on each detected beat.
    fn beat_drop_ramp(&self) -> SpeedCurve {
        let source = self.clip.as_ref().map_or(10.0, |clip| clip.info.duration);
        let beats: Vec<f64> = match &self.music {
            Some(music) if !music.beats.is_empty() => music.beats.clone(),
            _ => (1..=source.ceil() as usize)
                .map(|n| n as f64 * 1.5)
                .collect(),
        };
        let wide = Handle {
            influence: 0.7,
            speed_offset: 0.0,
        };
        let tip = Handle {
            influence: 0.1,
            speed_offset: 0.0,
        };
        let mut keys = vec![Keyframe::new(0.0, 40.0, Interpolation::Bezier)];
        let mut last = 0.0;
        for beat in beats {
            if beat - last < 0.6 {
                continue;
            }
            keys.push(Keyframe {
                out_handle: wide,
                ..Keyframe::new(beat - 0.2, 40.0, Interpolation::Bezier)
            });
            keys.push(Keyframe {
                in_handle: tip,
                out_handle: tip,
                ..Keyframe::new(beat, 350.0, Interpolation::Bezier)
            });
            keys.push(Keyframe {
                in_handle: wide,
                ..Keyframe::new(beat + 0.2, 40.0, Interpolation::Bezier)
            });
            last = beat;
        }
        SpeedCurve::from_keys(keys)
    }

    fn engine(&mut self, ui: &mut egui::Ui) {
        ui.spacing_mut().slider_width = 190.0;
        slider(ui, "Smoothness", &mut self.smoothness, 100.0, "%");
        slider(ui, "Motion Blur Shutter", &mut self.shutter, 360.0, "\u{00B0}");
        slider(ui, "Cut Sensitivity", &mut self.cut_sensitivity, 100.0, "%");
        ui.label(RichText::new("Target FPS").color(MUTED));
        ui.horizontal(|ui| {
            for fps in [60_u32, 120, 240] {
                let text = fps.to_string();
                if ui.add(toggle(&text, self.target_fps == fps)).clicked() {
                    self.target_fps = fps;
                }
            }
        });
    }

    fn export_card(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        let output = self.output_path();
        let (name, full) = output.as_deref().map_or_else(
            || {
                let hint = "Import a video first".to_string();
                (hint.clone(), hint)
            },
            |path| (file_label(path), path.display().to_string()),
        );
        ui.label(RichText::new("Output").color(MUTED));
        let label = egui::Label::new(RichText::new(name).color(Color32::WHITE));
        let _ = ui.add(label.truncate()).on_hover_text(full);
        if ui
            .add_enabled(output.is_some(), egui::Button::new("Browse..."))
            .clicked()
        {
            if let Some(current) = &output {
                let mut dialog = rfd::FileDialog::new()
                    .add_filter("MP4 video", &["mp4"])
                    .set_file_name(file_label(current));
                if let Some(folder) = current.parent() {
                    dialog = dialog.set_directory(folder);
                }
                if let Some(mut path) = dialog.save_file() {
                    path.set_extension("mp4");
                    self.custom_output = Some(path);
                }
            }
        }
        ui.add_space(4.0);
        match &self.music {
            Some(music) => pill(ui, &format!("Audio: {}", file_label(&music.path)), AMBER),
            None => pill(ui, "Audio: none (silent export)", MUTED),
        }
        ui.add_space(8.0);

        let width = ui.available_width();
        let ready = output.is_some() && self.export.is_none() && self.music_task.is_none();
        let clicked = ui
            .scope(|ui| {
                let widgets = &mut ui.visuals_mut().widgets;
                widgets.inactive.weak_bg_fill = RUBY;
                widgets.hovered.weak_bg_fill = RUBY_HOVER;
                widgets.active.weak_bg_fill = RUBY;
                let text = RichText::new("Export Video")
                    .strong()
                    .size(15.0)
                    .color(Color32::WHITE);
                let button = egui::Button::new(text).min_size(Vec2::new(width, 36.0));
                ui.add_enabled(ready, button).clicked()
            })
            .inner;
        if clicked {
            self.start_export(ctx);
        }
        if let Some(export) = &self.export {
            let bar = egui::ProgressBar::new(self.progress)
                .fill(RUBY)
                .show_percentage();
            let _ = ui.add(bar);
            if ui.button("Cancel").clicked() {
                export.cancel.store(true, Ordering::Relaxed);
            }
        }
    }

    // ----------------------------------------------------------------- preview

    fn update_texture(&mut self, ctx: &egui::Context) {
        let Some(clip) = &self.clip else {
            return;
        };
        if clip.frames.is_empty() {
            return;
        }
        let source = self.map.source_at(self.playhead);
        let index = ((source * clip.spec.fps).floor() as usize).min(clip.frames.len() - 1);
        if self.shown_frame == Some(index) {
            return;
        }
        let image = egui::ColorImage::from_rgb(
            [clip.spec.width, clip.spec.height],
            &clip.frames[index],
        );
        match &mut self.texture {
            Some(texture) => texture.set(image, egui::TextureOptions::LINEAR),
            None => {
                self.texture =
                    Some(ctx.load_texture("preview", image, egui::TextureOptions::LINEAR));
            }
        }
        self.shown_frame = Some(index);
    }

    fn preview(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        let full = ui.available_rect_before_wrap();
        let view = Rect::from_min_max(full.min, Pos2::new(full.max.x, full.max.y - TRANSPORT));
        let _ = ui.allocate_rect(view, Sense::hover());
        self.update_texture(ctx);
        let painter = ui.painter_at(view);
        painter.rect_filled(view, 6.0, CANVAS);
        painter.rect_stroke(view, 6.0, Stroke::new(1.0_f32, BORDER));
        match (&self.clip, &self.texture) {
            (Some(clip), Some(texture)) => {
                let size = Vec2::new(clip.info.width as f32, clip.info.height as f32);
                let room = view.size() - Vec2::splat(24.0);
                let scale = (room.x / size.x).min(room.y / size.y).max(0.0);
                let image = Rect::from_center_size(view.center(), size * scale);
                let uv = Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0));
                painter.image(texture.id(), image, uv, Color32::WHITE);
                painter.rect_stroke(image, 0.0, Stroke::new(1.0_f32, BORDER));
            }
            _ => {
                painter.text(
                    view.center(),
                    Align2::CENTER_CENTER,
                    "Drop a video here, or use Import Video",
                    FontId::proportional(15.0),
                    MUTED,
                );
            }
        }
        ui.add_space(6.0);
        ui.horizontal(|ui| self.transport(ui));
    }

    fn transport(&mut self, ui: &mut egui::Ui) {
        if ui.button("|<").clicked() {
            self.playing = false;
            self.seek(0.0);
        }
        if ui.button("<").clicked() {
            self.step(-1.0);
        }
        let icon = if self.playing { "\u{23F8}" } else { "\u{23F5}" };
        if ui.add(toggle(icon, self.playing)).clicked() {
            self.toggle_play();
        }
        if ui.button(">").clicked() {
            self.step(1.0);
        }
        if ui.button(">|").clicked() {
            self.playing = false;
            self.seek(self.length());
        }
        if ui.add(toggle("Loop", self.looping)).clicked() {
            self.looping = !self.looping;
        }
        ui.separator();
        self.timecode(ui);
        let text = format!(
            "{:.2}s   /   {}",
            self.playhead,
            format_timecode(self.length(), self.target_fps)
        );
        ui.label(RichText::new(text).monospace().color(MUTED));
    }

    fn timecode(&mut self, ui: &mut egui::Ui) {
        let fps = self.target_fps;
        if let Some(text) = &mut self.timecode_text {
            let edit = egui::TextEdit::singleline(text)
                .hint_text(format_timecode(self.playhead, fps))
                .desired_width(96.0)
                .font(FontId::monospace(15.0))
                .text_color(RUBY);
            let response = ui.add(edit);
            if self.focus_timecode {
                response.request_focus();
                self.focus_timecode = false;
            } else if response.lost_focus() {
                let jump = if ui.input(|input| input.key_pressed(Key::Enter)) {
                    parse_timecode(text, fps)
                } else {
                    None
                };
                self.timecode_text = None;
                if let Some(time) = jump {
                    self.playing = false;
                    self.seek(time);
                }
            }
        } else {
            let text = RichText::new(format_timecode(self.playhead, fps))
                .monospace()
                .size(15.0)
                .color(RUBY);
            let button = egui::Button::new(text).fill(CONTROL);
            if ui
                .add(button)
                .on_hover_text("Click to type MM:SS:FF or seconds")
                .clicked()
            {
                // Start empty so typing replaces the value; the hint shows it.
                self.timecode_text = Some(String::new());
                self.focus_timecode = true;
                ui.ctx().request_repaint();
            }
        }
    }

    // ------------------------------------------------------------------- graph

    fn graph(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| self.toolbar(ui));
        let (canvas, response) =
            ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        // The vertical scale is frozen while dragging so points do not jump.
        if self.drag.is_none() {
            let peak = self
                .curve
                .keys()
                .iter()
                .map(|key| {
                    key.speed
                        .max(key.speed + key.in_handle.speed_offset)
                        .max(key.speed + key.out_handle.speed_offset)
                })
                .fold(0.0_f64, f64::max);
            self.view_top = ((peak * 1.15 / 100.0).ceil() * 100.0)
                .max(400.0)
                .min(flow_core::MAX_SPEED * 1.2);
        }
        let area = Rect::from_min_max(
            Pos2::new(canvas.left() + 44.0, canvas.top() + RULER),
            Pos2::new(canvas.right() - 8.0, canvas.bottom() - 6.0),
        );
        if area.width() < 1.0 || area.height() < 1.0 {
            return;
        }
        let plot = Plot {
            area,
            start: self.view_start,
            span: self.view_span,
            top: self.view_top,
        };
        self.graph_input(ui, canvas, &response, plot);
        let plot = Plot {
            start: self.view_start,
            span: self.view_span,
            ..plot
        };
        self.paint_graph(ui, canvas, plot);
    }

    fn toolbar(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Graph").strong().color(Color32::WHITE));
        ui.separator();
        let active = self
            .selected
            .and_then(|i| self.curve.keys().get(i))
            .map_or(self.new_interpolation, |key| key.interpolation);
        let modes = [
            ("Bezier", Interpolation::Bezier),
            ("Linear", Interpolation::Linear),
            ("Hold", Interpolation::Hold),
        ];
        for (label, mode) in modes {
            if ui.add(toggle(label, active == mode)).clicked() {
                self.new_interpolation = mode;
                if let Some(index) = self.selected {
                    self.curve.set_interpolation(index, mode);
                    self.curve_changed();
                }
            }
        }
        ui.separator();
        if ui.add(toggle("Snap to Beats", self.snap)).clicked() {
            self.snap = !self.snap;
        }
        let locked = ui.input(|input| input.modifiers.shift);
        pill(
            ui,
            "Lock Axis (Shift)",
            if locked { RUBY_HOVER } else { MUTED },
        );
        let centre = self.view_start + self.view_span * 0.5;
        if ui.button("Zoom In (+)").clicked() {
            self.zoom(0.8, centre);
        }
        if ui.button("Zoom Out (-)").clicked() {
            self.zoom(1.25, centre);
        }
        if ui.button("Fit View").clicked() {
            self.fit_view();
        }
        ui.separator();
        let readout = self
            .selected
            .and_then(|i| self.curve.keys().get(i))
            .map_or_else(
                || "No keyframe selected".to_string(),
                |key| {
                    format!(
                        "Time {:.3}s   Speed {:.0}%   In/Out Influence {:.0}% / {:.0}%",
                        key.time,
                        key.speed,
                        key.in_handle.influence * 100.0,
                        key.out_handle.influence * 100.0
                    )
                },
            );
        ui.label(RichText::new(readout).color(MUTED));
    }

    /// Screen positions of the incoming and outgoing tangent handles.
    fn handle_points(&self, index: usize, plot: Plot) -> [Option<Pos2>; 2] {
        let keys = self.curve.keys();
        let Some(key) = keys.get(index) else {
            return [None, None];
        };
        let incoming = index
            .checked_sub(1)
            .map(|i| keys[i])
            .filter(|previous| previous.interpolation == Interpolation::Bezier)
            .map(|previous| {
                let reach = key.in_handle.influence * (key.time - previous.time);
                plot.point(key.time - reach, key.speed + key.in_handle.speed_offset)
            });
        let outgoing = keys
            .get(index + 1)
            .filter(|_| key.interpolation == Interpolation::Bezier)
            .map(|next| {
                let reach = key.out_handle.influence * (next.time - key.time);
                plot.point(key.time + reach, key.speed + key.out_handle.speed_offset)
            });
        [incoming, outgoing]
    }

    fn key_at(&self, position: Pos2, plot: Plot) -> Option<usize> {
        self.curve
            .keys()
            .iter()
            .position(|key| plot.point(key.time, key.speed).distance(position) <= HIT)
    }

    fn snapped(&self, time: f64, plot: Plot) -> f64 {
        if !self.snap {
            return time;
        }
        let Some(music) = &self.music else {
            return time;
        };
        let reach = plot.seconds(8.0);
        music
            .beats
            .iter()
            .copied()
            .filter(|beat| (beat - time).abs() <= reach)
            .min_by(|a, b| (a - time).abs().total_cmp(&(b - time).abs()))
            .unwrap_or(time)
    }

    fn begin_drag(&mut self, origin: Pos2, canvas: Rect, plot: Plot) -> Option<Drag> {
        if let Some(index) = self.selected {
            let [incoming, outgoing] = self.handle_points(index, plot);
            if outgoing.is_some_and(|p| p.distance(origin) <= HIT) {
                return Some(Drag::OutHandle(index));
            }
            if incoming.is_some_and(|p| p.distance(origin) <= HIT) {
                return Some(Drag::InHandle(index));
            }
        }
        if let Some(index) = self.key_at(origin, plot) {
            self.selected = Some(index);
            let key = self.curve.keys()[index];
            return Some(Drag::Key {
                index,
                time: key.time,
                speed: key.speed,
                origin,
            });
        }
        (canvas.contains(origin) && origin.y < plot.area.top()).then_some(Drag::Playhead)
    }

    fn apply_drag(&mut self, pointer: Pos2, delta: Vec2, shift: bool, plot: Plot) {
        match self.drag {
            Some(Drag::Key {
                index,
                time,
                speed,
                origin,
            }) => {
                let mut offset = pointer - origin;
                let lock_time = shift && offset.y.abs() > offset.x.abs();
                if lock_time {
                    offset.x = 0.0;
                } else if shift {
                    offset.y = 0.0;
                }
                let mut new_time = time + plot.seconds(offset.x);
                if !lock_time {
                    new_time = self.snapped(new_time, plot);
                }
                let new_speed = speed - f64::from(offset.y / plot.area.height()) * plot.top;
                self.curve.set_point(index, new_time, new_speed);
                self.curve_changed();
            }
            Some(Drag::InHandle(index)) => {
                let keys = self.curve.keys();
                let pair = (
                    keys.get(index).copied(),
                    index.checked_sub(1).and_then(|i| keys.get(i)).copied(),
                );
                if let (Some(key), Some(previous)) = pair {
                    let handle = Handle {
                        influence: (key.time - plot.time(pointer.x)) / (key.time - previous.time),
                        speed_offset: plot.speed(pointer.y) - key.speed,
                    };
                    self.curve.set_in_handle(index, handle);
                    self.curve_changed();
                }
            }
            Some(Drag::OutHandle(index)) => {
                let keys = self.curve.keys();
                let pair = (keys.get(index).copied(), keys.get(index + 1).copied());
                if let (Some(key), Some(next)) = pair {
                    let handle = Handle {
                        influence: (plot.time(pointer.x) - key.time) / (next.time - key.time),
                        speed_offset: plot.speed(pointer.y) - key.speed,
                    };
                    self.curve.set_out_handle(index, handle);
                    self.curve_changed();
                }
            }
            Some(Drag::Playhead) => self.seek(plot.time(pointer.x)),
            Some(Drag::Pan) => {
                self.view_start = (self.view_start - plot.seconds(delta.x)).max(0.0);
            }
            None => {}
        }
    }

    fn click_graph(&mut self, pointer: Pos2, canvas: Rect, plot: Plot) {
        if !canvas.contains(pointer) {
            return;
        }
        if pointer.y < plot.area.top() {
            self.seek(plot.time(pointer.x));
            return;
        }
        if let Some(index) = self.key_at(pointer, plot) {
            self.selected = Some(index);
            return;
        }
        if let Some(index) = self.selected {
            let handles = self.handle_points(index, plot);
            if handles.iter().flatten().any(|p| p.distance(pointer) <= HIT) {
                return;
            }
        }
        let time = plot.time(pointer.x).max(0.0);
        let curve_y = plot.point(time, self.curve.speed_at(time)).y;
        if (curve_y - pointer.y).abs() <= HIT {
            let time = self.snapped(time, plot);
            let key = Keyframe::new(time, self.curve.speed_at(time), self.new_interpolation);
            self.selected = Some(self.curve.insert(key));
            self.curve_changed();
        } else {
            self.selected = None;
        }
    }

    fn graph_input(
        &mut self,
        ui: &egui::Ui,
        canvas: Rect,
        response: &egui::Response,
        plot: Plot,
    ) {
        let (shift, alt, zoom) = ui.input(|input| {
            (
                input.modifiers.shift,
                input.modifiers.alt,
                input.zoom_delta(),
            )
        });
        if let Some(pointer) = response.hover_pos() {
            // egui reports Ctrl + wheel as a zoom gesture.
            if (zoom - 1.0).abs() > 0.001 {
                self.zoom(1.0 / f64::from(zoom), plot.time(pointer.x));
            }
        }
        if response.drag_started() {
            if let Some(origin) = ui.input(|input| input.pointer.press_origin()) {
                let primary = response.dragged_by(PointerButton::Primary);
                self.drag = if response.dragged_by(PointerButton::Middle) || (alt && primary) {
                    Some(Drag::Pan)
                } else if primary {
                    self.begin_drag(origin, canvas, plot)
                } else {
                    None
                };
            }
        }
        if response.dragged() {
            if let Some(pointer) = response.interact_pointer_pos() {
                self.apply_drag(pointer, response.drag_delta(), shift, plot);
            }
        }
        if response.drag_stopped() {
            self.drag = None;
        }
        if response.clicked() {
            if let Some(pointer) = response.interact_pointer_pos() {
                self.click_graph(pointer, canvas, plot);
            }
        }
        if response.secondary_clicked() {
            let hit = response
                .interact_pointer_pos()
                .and_then(|p| self.key_at(p, plot));
            if let Some(index) = hit {
                self.selected = Some(index);
                self.remove_selected();
            }
        }
    }

    fn paint_graph(&self, ui: &egui::Ui, canvas: Rect, plot: Plot) {
        let painter = ui.painter_at(canvas);
        painter.rect_filled(canvas, 6.0, CANVAS);
        painter.rect_stroke(canvas, 6.0, Stroke::new(1.0_f32, BORDER));
        let font = FontId::proportional(10.0);

        let grid = if plot.top > 600.0 { 200.0 } else { 100.0 };
        let mut speed = 0.0;
        while speed <= plot.top {
            let y = plot.point(plot.start, speed).y;
            let color = if speed == 100.0 { MUTED } else { BORDER };
            painter.hline(plot.area.x_range(), y, Stroke::new(1.0_f32, color));
            painter.text(
                Pos2::new(plot.area.left() - 6.0, y),
                Align2::RIGHT_CENTER,
                format!("{speed:.0}%"),
                font.clone(),
                MUTED,
            );
            speed += grid;
        }

        let step = [
            0.05_f64, 0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0, 30.0, 60.0, 120.0, 300.0,
        ]
        .into_iter()
        .find(|step| step / plot.span * f64::from(plot.area.width()) >= 60.0)
        .unwrap_or(600.0);
        let mut line = (plot.start / step).floor();
        while line * step <= plot.start + plot.span {
            let time = line * step;
            line += 1.0;
            if time < plot.start {
                continue;
            }
            let x = plot.point(time, 0.0).x;
            painter.vline(x, plot.area.y_range(), Stroke::new(1.0_f32, BORDER));
            painter.text(
                Pos2::new(x + 3.0, canvas.top() + 3.0),
                Align2::LEFT_TOP,
                format!("{time:.2}s"),
                font.clone(),
                MUTED,
            );
        }

        if let Some(music) = &self.music {
            let end = plot.start + plot.span;
            for &beat in &music.beats {
                if beat < plot.start || beat > end {
                    continue;
                }
                let x = plot.point(beat, 0.0).x;
                let faint = Stroke::new(1.0_f32, AMBER.gamma_multiply(0.25));
                painter.vline(x, plot.area.y_range(), faint);
                let bottom = plot.area.bottom();
                painter.vline(x, (bottom - 10.0)..=bottom, Stroke::new(2.0_f32, AMBER));
            }
        }

        let samples = (plot.area.width() / 2.0).ceil() as usize;
        let points: Vec<Pos2> = (0..=samples)
            .map(|i| {
                let time = plot.start + plot.span * i as f64 / samples as f64;
                plot.point(time, self.curve.speed_at(time))
            })
            .collect();
        let clipped = ui.painter_at(plot.area);
        clipped.add(Shape::line(points.clone(), Stroke::new(7.0_f32, GLOW)));
        clipped.add(Shape::line(points, Stroke::new(2.0_f32, RUBY)));

        let keys = self.curve.keys();
        if let Some(index) = self.selected {
            if let Some(key) = keys.get(index) {
                let anchor = plot.point(key.time, key.speed);
                for handle in self.handle_points(index, plot).into_iter().flatten() {
                    painter.line_segment([anchor, handle], Stroke::new(1.5_f32, YELLOW));
                    painter.circle_filled(handle, 4.5, YELLOW);
                }
            }
        }
        for (index, key) in keys.iter().enumerate() {
            let fill = if self.selected == Some(index) {
                YELLOW
            } else {
                RUBY
            };
            let centre = plot.point(key.time, key.speed);
            painter.circle(centre, 5.5, fill, Stroke::new(1.5_f32, Color32::WHITE));
        }

        let x = plot.point(self.playhead, 0.0).x;
        painter.vline(x, canvas.y_range(), Stroke::new(1.5_f32, RUBY_HOVER));
        painter.circle_filled(Pos2::new(x, canvas.top() + 4.0), 4.0, RUBY);
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let before = self.playhead;
        self.poll();
        self.handle_input(ctx);
        self.advance_playback(ctx);

        egui::TopBottomPanel::top("header")
            .exact_height(40.0)
            .frame(panel(PANEL, 12.0, 4.0))
            .show(ctx, |ui| self.header(ui, ctx));
        egui::TopBottomPanel::bottom("graph")
            .exact_height(260.0)
            .frame(panel(PANEL, 8.0, 6.0))
            .show(ctx, |ui| self.graph(ui));
        egui::SidePanel::right("inspector")
            .exact_width(320.0)
            .resizable(false)
            .frame(panel(CANVAS, 10.0, 10.0))
            .show(ctx, |ui| self.inspector(ui, ctx));
        egui::CentralPanel::default()
            .frame(panel(PANEL, 10.0, 10.0))
            .show(ctx, |ui| self.preview(ui, ctx));

        if (self.playhead - before).abs() > f64::EPSILON {
            ctx.request_repaint();
        }
    }
}

fn apply_theme(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::dark();
    visuals.panel_fill = PANEL;
    visuals.window_fill = PANEL;
    visuals.extreme_bg_color = CONTROL;
    visuals.slider_trailing_fill = true;
    visuals.selection.bg_fill = RUBY;
    visuals.selection.stroke = Stroke::new(1.0_f32, Color32::WHITE);
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, BORDER);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, Color32::WHITE);
    let widgets = &mut visuals.widgets;
    for (style, fill, outline) in [
        (&mut widgets.inactive, CONTROL, BORDER),
        (&mut widgets.hovered, BORDER, RUBY_HOVER),
        (&mut widgets.active, RUBY, RUBY),
        (&mut widgets.open, CONTROL, BORDER),
    ] {
        style.bg_fill = fill;
        style.weak_bg_fill = fill;
        style.bg_stroke = Stroke::new(1.0_f32, outline);
        style.fg_stroke = Stroke::new(1.0_f32, Color32::WHITE);
        style.rounding = egui::Rounding::same(6.0);
    }
    ctx.set_theme(egui::Theme::Dark);
    ctx.set_visuals(visuals);
}

fn panel(fill: Color32, x: f32, y: f32) -> egui::Frame {
    egui::Frame::none()
        .fill(fill)
        .inner_margin(Margin::symmetric(x, y))
}

fn card(ui: &mut egui::Ui, title: &str, contents: impl FnOnce(&mut egui::Ui)) {
    egui::Frame::none()
        .fill(PANEL)
        .stroke(Stroke::new(1.0_f32, BORDER))
        .rounding(6.0)
        .inner_margin(Margin::same(10.0))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(RichText::new(title).strong().color(Color32::WHITE));
            ui.add_space(6.0);
            contents(ui);
        });
    ui.add_space(8.0);
}

fn pill(ui: &mut egui::Ui, text: &str, color: Color32) {
    egui::Frame::none()
        .fill(CONTROL)
        .stroke(Stroke::new(1.0_f32, BORDER))
        .rounding(10.0)
        .inner_margin(Margin::symmetric(8.0, 2.0))
        .show(ui, |ui| {
            let label = egui::Label::new(RichText::new(text).size(11.0).color(color));
            let _ = ui.add(label.truncate());
        });
}

fn toggle(text: &str, on: bool) -> egui::Button<'static> {
    egui::Button::new(RichText::new(text).color(Color32::WHITE)).fill(if on {
        RUBY
    } else {
        CONTROL
    })
}

fn slider(ui: &mut egui::Ui, label: &str, value: &mut f32, max: f32, unit: &str) {
    ui.label(RichText::new(label).color(MUTED));
    let widget = egui::Slider::new(value, 0.0..=max)
        .suffix(unit)
        .fixed_decimals(0);
    let _ = ui.add(widget);
}

fn file_label(path: &Path) -> String {
    path.file_name().map_or_else(
        || path.display().to_string(),
        |name| name.to_string_lossy().into_owned(),
    )
}

fn has_extension(path: &Path, types: &[&str]) -> bool {
    path.extension()
        .and_then(|extension| extension.to_str())
        .is_some_and(|extension| types.iter().any(|t| extension.eq_ignore_ascii_case(t)))
}

fn format_timecode(time: f64, fps: u32) -> String {
    let total = (time * f64::from(fps) + 0.000_001).floor() as u64;
    let fps = u64::from(fps);
    let seconds = total / fps;
    format!(
        "{:02}:{:02}:{:02}",
        seconds / 60,
        seconds % 60,
        total % fps
    )
}

/// Accepts `MM:SS:FF` or plain seconds.
fn parse_timecode(text: &str, fps: u32) -> Option<f64> {
    let parts: Vec<&str> = text.trim().split(':').collect();
    let time = match parts.as_slice() {
        [seconds] => seconds.parse::<f64>().ok(),
        [minutes, seconds, frames] => match (
            minutes.parse::<u32>(),
            seconds.parse::<u32>(),
            frames.parse::<u32>(),
        ) {
            (Ok(minutes), Ok(seconds), Ok(frames)) => Some(
                f64::from(minutes) * 60.0
                    + f64::from(seconds)
                    + f64::from(frames) / f64::from(fps),
            ),
            _ => None,
        },
        _ => None,
    };
    time.filter(|value| value.is_finite() && *value >= 0.0)
}

fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Aero Velocity 1.0.0")
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([1100.0, 720.0]),
        ..Default::default()
    };
    eframe::run_native(
        "Aero Velocity",
        options,
        Box::new(|cc| Ok(Box::new(App::new(&cc.egui_ctx)))),
    )
}
'@

if (Test-Path -LiteralPath $Backup) {
    Write-Host "Previous files were saved to $Backup"
}
Write-Host 'Done. Next: cargo build --release'
