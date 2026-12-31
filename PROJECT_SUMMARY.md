# Aero Editing Suite — Project Summary & Architecture Notes

## 1. Aero Ruby (`v1.0.0` — Released)
* **Local Path:** `C:\Users\jhenn\Aero-Ruby-fx`
* **GitHub Repository:** `https://github.com/Aerooffical/Aero-Ruby-fx`
* **EffectCraft Install Folder:** `%APPDATA%\EffectCraft\Plug-ins\`
* **Target ABI:** EffectCraft WebAssembly ABI 1 (`wasm32-unknown-unknown`, `cdylib`, zero host imports, deterministic frame-key hashing, premultiplied `f32` RGBA pixels in place).

### Included Plug-ins (16 Total, `Ruby` Category)
1. `r_blurchroma` (`r_blur_chroma.wasm`) — Independent per-channel Red/Green/Blue Gaussian blur.
2. `r_digitaldamage` (`r_digital_damage.wasm`) — Glitch macroblock shifting, RGB channel dropouts, and scanline tearing.
3. `r_dissolvedistort` (`r_dissolve_distort.wasm`) — Transition dissolve driven by wave/noise distortion and RGB split peaking at mid-transition.
4. `r_embossshiny` (`r_emboss_shiny.wasm`) — Metallic/glossy 3D normal-map relief with Phong specular highlights (`Bumps Smooth`, `Highlight Size`, light angle).
5. `r_filmroll` (`r_film_roll.wasm`) — Film-strip vertical/horizontal roll transition with sprocket motion blur and mid-roll exposure flash.
6. `r_flicker` (`r_flicker.wasm`) — Frame-accurate deterministic luminance and per-channel color flicker (`Random`, `Sine`, `Square`, `Sawtooth`).
7. `r_glint` (`r_glint.wasm`) — Multi-point (`4`, `6`, `8`) highlight starburst spikes with spectral rainbow chroma shift.
8. `r_halftone` (`r_halftone.wasm`) — Print-style dot screen pattern (`Monochrome`, `CMYK`, `RGB`) with adjustable dot size and angle.
9. `r_heavenlyrays` (`r_heavenlyrays.wasm`) — Cinematic volumetric god rays with directional/radial light shafts, tinting, and chromatic shimmer.
10. `r_pixelsort` (`r_pixel_sort.wasm`) — Threshold-gated pixel sorting along horizontal or vertical spans (`Luminance`, `Hue`, `Saturation`).
11. `r_rackdefocus` (`r_rack_defocus.wasm`) — Camera lens bokeh blur with polygonal iris shapes (`Circle`, `Hexagon`, `Octagon`) and specular highlight boost.
12. `r_rays` (`r_rays.wasm`) — Radial volumetric light rays radiating from a movable 2D source point with exponential decay.
13. `r_scanlines` (`r_scanlines.wasm`) — CRT/broadcast scanline modulation with adjustable frequency, sharpness, angle, and RGB subpixel mask.
14. `r_warpbubble` (`r_warp_bubble.wasm`) — Multi-octave organic noise distortion radiating from a movable center point.
15. `r_warpchroma` (`r_warp_chroma.wasm`) — Per-channel RGB zoom, shift, and rotation chromatic aberration warp with radial falloff.
16. `r_warpwaves` (`r_warp_waves.wasm`) — Directional sinusoidal wave distortion with optional RGB phase dispersion.

---

## 2. Aero Velocity (`v0.1.0-beta` — Released)
* **Local Path:** `C:\Users\jhenn\Aero-Velocity`
* **Compiled Binary:** `C:\Users\jhenn\Aero-Velocity\target\release\aero-velocity.exe`
* **GitHub Repository:** `https://github.com/Aerooffical/Aero-Velocity-Application` (`sha256` Git object format)
* **External Runtime Requirement:** `FFmpeg` (`ffmpeg` and `ffprobe` installed via `winget install -e --id Gyan.FFmpeg`).

### Architecture (`crates/flow-core` + `crates/aero-velocity-app`)
* **Optical Flow Engine (`flow-core`):**
  * 3-level coarse-to-fine luma pyramid (`1x`, `0.5x`, `0.25x`) starting block-matching from `0.5x` using fast Diamond Search (`±6` radius, `8×8` blocks) + parabolic sub-pixel refinement + `3×3` vector median + edge-preserving bilateral smoothing (`rayon` multi-threaded).
  * Adaptive cost metric switching automatically between **SAD** and **ZNCC** during flashes/fades.
  * Bidirectional forward/backward consistency occlusion check + 1-step midpoint warp + vector-aligned motion blur (`0°–360°` shutter angle) + automatic scene-cut detection.
  * Monotone Fritsch-Carlson cubic Hermite `Speed %` curve (`10% – 500%`) + FFT spectral-flux audio beat detector (`22050 Hz` mono).
  * Hardware-accelerated H.264 export via auto-detected NVIDIA `h264_nvenc` (probed at `256×256`), with automatic fallback to CPU `libx264`.
* **Desktop Studio GUI (`aero-velocity-app`):**
  * Built with `eframe` / `egui` (`0.29`), drag-and-drop `.mp4`/`.mov`/`.mkv` video and `.mp3`/`.wav` audio, logarithmic `Speed %` curve editor, beat marker ticks, and scrubbed live preview.

### Planned Upgrades for `Aero Velocity v1.0.0`
* Draggable After Effects–style Bezier ease-in/ease-out tangent handles on keyframes.
* `Shift`-drag axis locking (lock vertical speed or horizontal time) + timeline zoom/pan (`Ctrl + Scroll`) + snap-to-beat toggle.
* Sleek dark studio UI overhaul, `Spacebar` live preview playback, and custom output path/file browser buttons.

---

## 3. EffectCraft Project Storage
* **Saved Projects & Custom Auto-Save Folder:** `C:\Users\jhenn\Videos\EffectCraft Projects`
* **Build Commands:**
  * Rebuild all 16 Ruby Wasm plug-ins: `cd C:\Users\jhenn\Aero-Ruby-fx; python package.py`
  * Rebuild Aero Velocity `.exe`: `cd C:\Users\jhenn\Aero-Velocity; cargo build --release`