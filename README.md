# Aero-Velocity-Application (v1.0.0)
Hello, Aero here, I'm not gonna lie to you this is also vibe coded, no pride no sales pitch just honesty. So yeah that's why this isn't paid, just like all this on my github this will be subject to change, I will update this. And hopefully one day all these tools for editing will be human coded by me as soon as i learn how to code them! Not trying to come off as arrogant or anything bad i just want tools for the EffectCraft community, though this can be used by anyone provided they can run this (basically anyone in the world with a windows PC). Enough filler here it is:

## What's Included?
* **Topaz-Inspired UI with Ruby, Black & Grey Studio UI:** Sleek obsidian (`#0B0B0E`) preview stage, charcoal (`#141419`) inspector cards, crisp white typography, and signature Aero Ruby (`#E11D48`) accents with native Windows Open/Save file dialogs alongside drag-and-drop.
* **After Effects–Style Speed Graph (`0% – 500%+`):** Collapsible `Graph` drawer with draggable Bezier tangent handles, one-click `Easy Ease`, `Bezier` / `Linear` / `Hold` interpolation modes, `Shift`-drag axis locking, `Ctrl + Scroll` zoom & pan, and one-click presets (`Constant 25%`, `Beat Drop Ramp`, `Smooth 120fps`, `Reset 100%`).
* **Playable AE Transport & Editable Timecode Jumper:** Full playback controls (`|<`, `<`, `Spacebar` Play/Pause, `>`, `>|`, `Loop`), interactive Ruby scrub bar, and a clickable `MM:SS:FF` timecode box where you can type any timestamp or seconds to jump straight to that frame.
* **Twixtor-Style Optical Flow Engine:** 3-level coarse-to-fine pyramid optical flow with fast Diamond Search, bidirectional occlusion masking, vector-aligned motion blur (`0°–360°` shutter angle), and automatic scene-cut detection.
* **Built-In Beat Marker Overlay & Snapping:** Drag or import an `.mp3` or `.wav` song to auto-detect beat transients on the timeline, with a `Snap to Beats` toggle for locking keyframes onto beats.
* **Multi-GPU Hardware Acceleration:** Automatically detects and uses NVIDIA (`h264_nvenc`), AMD (`h264_amf`), or Intel (`h264_qsv`) hardware encoding (with automatic CPU `libx264` fallback).

## How to use:
1. Make sure **[FFmpeg](https://ffmpeg.org)** (`ffmpeg` and `ffprobe`) is installed and on your Windows `PATH` (`winget install -e --id Gyan.FFmpeg`).
2. Download **`Aero-Velocity-v1.0.0-Windows-x64.zip`** from the [Releases](../../releases) page, extract it, and run **`aero-velocity.exe`**.
3. Drag and drop any `.mp4`, `.mov`, or `.mkv` video clip (plus an optional `.mp3` or `.wav` track for beat markers) onto the window, adjust your curve, and click **Render**.

## DISCLAIMER!
This is still in Beta so you, the user, is like the beta tester to a game before It's release into the world, just imagine that but on a smaller scale. Bugs are to be expected, It's not the most beautiful software but it works, It's currently not signed but that will change soon! Legal disclaimer, I am not copying nor am I claiming that this application is Twixtor or Topaz, It is simply used as an example and a heavy inspiration. With that being said editors, have a nice time on Aero-Velocity, wish y'all a nice day.