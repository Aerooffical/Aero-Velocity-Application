#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

const RUBY_EMBLEM_PNG: &[u8] = include_bytes!("../../../assets/aero-ruby.png");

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
    show_graph: bool,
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
            show_graph: true,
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
            let emblem_id = egui::Id::new("aero_velocity_emblem_tex");
            let tex = ctx.data_mut(|d| d.get_temp::<egui::TextureHandle>(emblem_id)).unwrap_or_else(|| {
                let t = load_emblem(ctx);
                ctx.data_mut(|d| d.insert_temp(emblem_id, t.clone()));
                t
            });
            let aspect = tex.aspect_ratio().max(0.2);
            ui.add_space(4.0);
            ui.image((tex.id(), egui::vec2(26.0 * aspect, 26.0)));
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
        if ui.add(toggle("Graph", self.show_graph)).on_hover_text("Toggle After Effects Speed Graph").clicked() {
            self.show_graph = !self.show_graph;
        }
        ui.separator();
        self.timecode(ui);
        let len = self.length().max(0.01);
        let mut t = self.playhead;
        ui.spacing_mut().slider_width = (ui.available_width() - 150.0).max(80.0);
        if ui.add(egui::Slider::new(&mut t, 0.0..=len).show_value(false)).changed() {
            self.playing = false;
            self.seek(t);
        }
        let text = format!(
            "{:.2}s / {}",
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
        if ui.button("Easy Ease").on_hover_text("Smooth selected keyframe tangents").clicked() {
            if let Some(i) = self.selected {
                self.curve.set_interpolation(i, Interpolation::Bezier);
                self.curve.set_in_handle(i, Handle { influence: 0.45, speed_offset: 0.0 });
                self.curve.set_out_handle(i, Handle { influence: 0.45, speed_offset: 0.0 });
                self.curve_changed();
            }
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
        if points.len() >= 2 {
            let mut mesh = egui::Mesh::default();
            let fill_top = Color32::from_rgba_unmultiplied(0xE1, 0x1D, 0x48, 48);
            let fill_bot = Color32::from_rgba_unmultiplied(0xE1, 0x1D, 0x48, 4);
            let bottom_y = plot.area.bottom();
            for p in &points {
                let idx = mesh.vertices.len() as u32;
                mesh.colored_vertex(*p, fill_top);
                mesh.colored_vertex(Pos2::new(p.x, bottom_y), fill_bot);
                if idx >= 2 {
                    mesh.add_triangle(idx - 2, idx - 1, idx);
                    mesh.add_triangle(idx - 1, idx + 1, idx);
                }
            }
            clipped.add(Shape::mesh(mesh));
        }
        clipped.add(Shape::line(points.clone(), Stroke::new(8.0_f32, GLOW)));
        clipped.add(Shape::line(points, Stroke::new(2.5_f32, RUBY)));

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
        if self.show_graph {
            egui::TopBottomPanel::bottom("graph")
                .exact_height(290.0)
                .frame(panel(PANEL, 10.0, 8.0))
                .show(ctx, |ui| self.graph(ui));
        }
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
            .with_icon(load_window_icon())
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([1100.0, 720.0]),
        ..Default::default()
    };
    eframe::run_native(
        "Aero Velocity",
        options,
        Box::new(|cc| { apply_theme(&cc.egui_ctx); Ok(Box::new(App::new(&cc.egui_ctx))) }),
    )
}

fn clean_ruby_rgba() -> (u32, u32, Vec<u8>) {
    let Ok(decoded) = image::load_from_memory(RUBY_EMBLEM_PNG) else {
        return (1, 1, vec![0, 0, 0, 0]);
    };
    let mut img = decoded.to_rgba8();
    let (w, h) = img.dimensions();
    let mut visited = vec![false; (w * h) as usize];
    let mut stack = Vec::new();
    let is_bg = |p: &image::Rgba<u8>| -> bool {
        p[3] < 20 || (p[0] > 235 && p[1] > 235 && p[2] > 235)
    };
    for x in 0..w {
        for y in [0, h.saturating_sub(1)] {
            let idx = (y * w + x) as usize;
            if !visited[idx] && is_bg(img.get_pixel(x, y)) {
                visited[idx] = true;
                stack.push((x, y));
            }
        }
    }
    for y in 0..h {
        for x in [0, w.saturating_sub(1)] {
            let idx = (y * w + x) as usize;
            if !visited[idx] && is_bg(img.get_pixel(x, y)) {
                visited[idx] = true;
                stack.push((x, y));
            }
        }
    }
    while let Some((cx, cy)) = stack.pop() {
        img.put_pixel(cx, cy, image::Rgba([0, 0, 0, 0]));
        for (dx, dy) in [(-1i32, 0), (1, 0), (0, -1), (0, 1)] {
            let nx = cx as i32 + dx;
            let ny = cy as i32 + dy;
            if nx >= 0 && ny >= 0 && (nx as u32) < w && (ny as u32) < h {
                let ux = nx as u32;
                let uy = ny as u32;
                let idx = (uy * w + ux) as usize;
                if !visited[idx] && is_bg(img.get_pixel(ux, uy)) {
                    visited[idx] = true;
                    stack.push((ux, uy));
                }
            }
        }
    }
    let (mut min_x, mut min_y, mut max_x, mut max_y) = (w, h, 0u32, 0u32);
    for y in 0..h {
        for x in 0..w {
            if img.get_pixel(x, y)[3] > 10 {
                min_x = min_x.min(x);
                min_y = min_y.min(y);
                max_x = max_x.max(x);
                max_y = max_y.max(y);
            }
        }
    }
    if min_x <= max_x && min_y <= max_y {
        let (cw, ch) = (max_x - min_x + 1, max_y - min_y + 1);
        let cropped = image::imageops::crop_imm(&img, min_x, min_y, cw, ch).to_image();
        (cw, ch, cropped.into_raw())
    } else {
        (w, h, img.into_raw())
    }
}

fn load_window_icon() -> egui::IconData {
    let (cw, ch, rgba) = clean_ruby_rgba();
    let side = cw.max(ch);
    let mut sq = vec![0u8; (side * side * 4) as usize];
    let ox = (side - cw) / 2;
    let oy = (side - ch) / 2;
    for y in 0..ch {
        for x in 0..cw {
            let src = ((y * cw + x) * 4) as usize;
            let dst = (((y + oy) * side + (x + ox)) * 4) as usize;
            sq[dst..dst + 4].copy_from_slice(&rgba[src..src + 4]);
        }
    }
    egui::IconData { rgba: sq, width: side, height: side }
}

fn load_emblem(ctx: &egui::Context) -> egui::TextureHandle {
    let (w, h, rgba) = clean_ruby_rgba();
    let color = egui::ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &rgba);
    ctx.load_texture("aero_velocity_emblem", color, egui::TextureOptions::LINEAR)
}
