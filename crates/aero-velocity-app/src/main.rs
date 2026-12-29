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
                egui::Stroke::new(1.0_f32, egui::Color32::from_gray(shade)),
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
                egui::Stroke::new(1.0_f32, egui::Color32::from_rgba_unmultiplied(255, 170, 40, 90)),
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
            egui::Stroke::new(2.0_f32, egui::Color32::from_rgb(80, 200, 255)),
        ));
        for key in self.curve.keys() {
            let centre = egui::pos2(x_of(key.time), y_of(key.speed));
            painter.circle_filled(centre, 5.0, egui::Color32::WHITE);
        }
        let px = x_of(self.playhead);
        painter.line_segment(
            [egui::pos2(px, plot.top()), egui::pos2(px, plot.bottom())],
            egui::Stroke::new(1.5_f32, egui::Color32::RED),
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
