# Aero Velocity — Twixtor-Style Optical Flow Studio (Rust + eframe)

## Architecture
Workspace with two crates (`resolver = "2"`, edition `2021`):
1. `crates/flow-core` (library):
   - **3-Level Coarse-to-Fine Pyramid Optical Flow**: Downsample luma planes (1x, 0.5x, 0.25x), run coarse-to-fine SAD/ZNCC block matching (8x8 blocks, search radius +-6 per pyramid level) + sub-pixel parabolic refinement + 3x3 vector median/bilateral smoothing, parallelized with `rayon`.
   - **Bidirectional Occlusion-Aware Frame Synthesis**: Compute forward flow `F_{0->1}` and backward flow `F_{1->0}`, detect occluded pixels via forward-backward consistency check (`|F_{0->1}(x) + F_{1->0}(x + F_{0->1}(x))| > threshold`), warp both frames to fractional `alpha in [0, 1]` via bilinear sampling, and blend cleanly without ghosting.
   - **Scene-Cut Detection**: Mean absolute luma difference + histogram delta threshold; disables interpolation across hard cuts (nearest-frame hold).
   - **Keyframed Speed % Curve**: Piecewise cubic/Hermite `Speed %` curve (`10%` to `500%`) integrated numerically into source frame timestamps `src_time(out_frame)` for target output FPS (`60`, `120`, `240`).
   - **Audio Beat Detector**: Decode audio via `ffmpeg` (`f32le` mono 22050 Hz), compute spectral/band-energy onset flux + adaptive peak picking to return exact beat timestamps (seconds) for timeline markers.
   - **FFmpeg Video I/O**: Probe resolution/fps/duration via `ffprobe`, stream raw RGB24 frames in via `ffmpeg` stdout pipe, stream synthesized RGB24 frames out via `ffmpeg` stdin pipe (`libx264 -crf 16 -pix_fmt yuv420p` + mux original audio if constant speed or muted/time-stretched).
2. `crates/aero-velocity-app` (binary `aero-velocity`):
   - Native dark-mode drag-and-drop desktop UI using `eframe` / `egui` (`0.29` or `0.30`).
   - Drag-and-drop `.mp4`/`.mov`/`.mkv` video and `.mp3`/`.wav` audio onto the window.
   - Interactive `Speed %` curve editor (click to add keyframes, drag points, presets: `Constant 25%`, `Beat Drop Ramp`, `Smooth 120fps`), beat marker ticks overlaid on the timeline, scrubbed frame preview texture, optical flow settings (`Smoothness`, `Motion Blur Shutter 0-360`, `Cut Sensitivity`, `Target FPS`), and background render progress bar + Cancel button.