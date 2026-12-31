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
    Amf,
    Qsv,
    X264,
}

impl Encoder {
    pub fn name(self) -> &'static str {
        match self {
            Self::Nvenc => "h264_nvenc",
            Self::Amf => "h264_amf",
            Self::Qsv => "h264_qsv",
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
            Self::Amf => &[
                "-c:v",
                "h264_amf",
                "-quality",
                "balanced",
                "-rc",
                "cqp",
                "-qp_i",
                "18",
                "-qp_p",
                "18",
            ],
            Self::Qsv => &["-c:v", "h264_qsv", "-global_quality", "18"],
            Self::X264 => &["-c:v", "libx264", "-preset", "medium", "-crf", "18"],
        }
    }
}

fn probe_encoder(codec: &str) -> bool {
    tool("ffmpeg")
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
            codec,
            "-f",
            "null",
            "-",
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok_and(|status| status.success())
}

/// Probes NVIDIA, AMD, and Intel hardware encoders in priority order, falling back to libx264.
pub fn select_encoder() -> Encoder {
    if probe_encoder("h264_nvenc") {
        Encoder::Nvenc
    } else if probe_encoder("h264_amf") {
        Encoder::Amf
    } else if probe_encoder("h264_qsv") {
        Encoder::Qsv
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
