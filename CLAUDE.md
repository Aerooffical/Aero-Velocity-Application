# Aero Velocity v1.0.0 — Topaz-Inspired Dark Studio & AE Graph Overhaul

## Visual Theme & Topaz-Inspired Studio Layout
- **Color Palette:**
  - Deep Obsidian Canvas: `#0B0B0E` (viewport & preview backdrop)
  - Charcoal Panels / Cards: `#141419` with `#262630` 1px borders and `6px` rounded corners
  - Elevated Controls / Inputs: `#1E1E26`
  - **Aero Ruby Primary Accent:** `#E11D48` (hover `#F43F5E`, subtle glow `#E11D4833`) for active curves, primary Render CTA, playhead, and selected toggles
  - Beat Marker Accent: `#F59E0B` (amber ticks)
  - Typography: Crisp pure white `#FFFFFF` primary labels/headings, `#A1A1AA` secondary labels
- **Layout Structure (Topaz Video AI–inspired, streamlined):**
  - **Top Header Bar (`40px`):** `AERO VELOCITY` badge in Ruby/White, **Import Video** & **Import Audio** file dialog buttons (`rfd` crate) alongside drag-and-drop, loaded media pill badges, and status indicator.
  - **Center Preview Viewport:** Dark `#0B0B0E` matte frame with aspect-ratio-locked video preview, subtle border, and an **AE-Style Transport & Timecode Bar** docked directly beneath it:
    - Transport buttons: `|<` (First Frame), `<` (Step -1 Frame), `? / ?` (Play/Pause, also bound to `Spacebar` with real-time frame stepping), `>` (Step +1 Frame), `>|` (Last Frame), plus a `Loop` toggle.
    - **Editable AE-Style Timecode Jump Box (`MM:SS:FF` and seconds):** Clicking the Ruby-accented timecode display turns it into an editable text input (e.g., typing `00:04:15` or `4.25` and pressing `Enter` immediately jumps the playhead and updates the preview frame).
  - **Right Inspector Sidebar (`320px`, card-grouped Topaz style):**
    - Card 1 — **Presets & Curve Mode:** `Constant 25%`, `Beat Drop Ramp`, `Smooth 120fps`, `Reset 100%`.
    - Card 2 — **Optical Flow Engine:** `Smoothness` (`0–100%`), `Motion Blur Shutter` (`0°–360°`), `Cut Sensitivity` (`0–100%`), `Target FPS` (`60` / `120` / `240` segmented pills).
    - Card 3 — **Export:** Custom output path selector (`Browse...` via `rfd` + auto `<name>_velocity.mp4` default), audio status pill, full-width Ruby **Export Video** button, and progress bar + Cancel button.
  - **Bottom Graph Editor Dock (`260px`):**
    - **Graph Toolbar ("Graph" Menu Strip):**
      - Interpolation mode selector (`Bezier` / `Linear` / `Hold`), `Snap to Beats` toggle, `Lock Axis (Shift)` indicator, `Zoom In (+)`, `Zoom Out (-)`, `Fit View`, and keyframe readout (`Time`, `Speed %`, `In/Out Influence %`).
    - **After Effects–Style Speed Graph Canvas:**
      - Cubic Bezier segments with **draggable yellow/ruby tangent handles** (`in_tangent`, `out_tangent`) on the selected keyframe so editors can sculpt sharp velocity spikes and smooth ease-ins/outs just like AE's Speed Graph.
      - Hold `Shift` while dragging a keyframe to lock either horizontal (time) or vertical (speed %) movement.
      - `Ctrl + Mouse Wheel` to zoom horizontally into specific beats; middle-mouse or `Alt + Drag` to pan.
      - Click empty curve to insert keyframe, drag keyframe to move (snapping to orange beat markers when `Snap to Beats` is on), right-click or `Delete` key to remove.

## Technical Constraints
- Keep `crates/flow-core` fast Diamond Search (`0.5x` pyramid base), bidirectional occlusion masking, adaptive SAD/ZNCC, and `h264_nvenc` (`256x256` probe) + `libx264` fallback intact, adding per-keyframe cubic Bezier `in_handle` / `out_handle` evaluation to `SpeedCurve`.
- Add `rfd = "0.15"` to `crates/aero-velocity-app/Cargo.toml` for native Windows Open/Save file dialogs.
- Use explicit `_f32` suffixes on `egui::Stroke::new` widths so `cargo build --release` compiles with zero warnings.