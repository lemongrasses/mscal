# M6j7 — Global visual polish pass

Wave: `wave/phase1-m6j7-global-visual-polish`
Base: `chore/agent-workflow-contract-v2` @ `712feec`
Scope: visual/UX refinement only — no workflow-behavior, calibration-math,
CLI, schema, path-semantics, or native-dialog backend changes.

## Shared visual system (`gui/workbench/ui_util.*`)

- `draw_badge(text, color)` — pill badge: tinted rounded background plus the
  status word itself. `draw_status_badge` now renders through it, so status
  is always readable as text, never color-only.
- `draw_action_button` / `draw_primary_action_button` — buttons that explain
  themselves: rendered disabled with a tooltip giving the missing
  prerequisite. Used by Load / Scan / Run / Save / Export actions across all
  pages (existing enable conditions unchanged).
- `draw_value_ellipsized(value)` — single-line clip keeping the informative
  tail of long paths, with a full-value hover tooltip.
- `draw_key_value` — values now start at a shared column so stacked rows
  align.
- `use_narrow_layout(min_width)` — deterministic narrow-viewport predicate
  shared by all pages.
- App style pass (`main.cpp`): readable disabled controls
  (`DisabledAlpha 0.45`), consistent cell padding, scrollbar metrics, and
  rounded popups/tooltips. Theme stays dark; no docking, no `imgui.ini`.

## Glyph policy (font-safe stepper and labels)

The ImGui default font covers Basic Latin + Latin-1 only; U+2000+ characters
(ellipsis, arrows, check marks, circles, em dashes) rendered as `?` boxes.

- Stepper: `[x] 1 Data > [ ] 2 Config ...` (was `✓`/`○`); it also wraps to a
  new line on narrow pages instead of overflowing.
- `Browse…` → `Browse...`, `Open artifacts.yaml…` → `...`,
  `(running…)`/`Running…` → ASCII, `Dataset → Detect` → `Dataset -> Detect`,
  em dashes in status strings → `-`, Allan unit placeholder `—` → `-`.
- `²` and `×` stay (Latin-1, rendered correctly).
- Enforced by `e2e_native_gui_visual_polish`: no out-of-range glyph (raw or
  `\x`-escaped) on any string-literal line in `gui/workbench` or
  `apps/mscal_gui`.

## Sidebar and menu cleanup

- Sidebar: explicit hover (dim slate) / pressed (blue) / active (blue row,
  white text) states, vertically centered 26 px entries, "Phase 1" subtitle,
  and a version footer (`mscal <version>`) pinned to the bottom.
- `active_mode` remains the single source of truth; `pending_mode` remains
  one-shot; no tab bar, no docking.
- Removed the stale M5f **View menu** ("Sessions / Artifacts",
  "Welcome / Artifact Summary" disabled placeholders). File and Help menus
  are unchanged.

## Narrow-viewport fallback

Deterministic width thresholds; below them multi-column pages stack to one
full-width column (children switch to auto-height):

- Home: 2x2 cards → 1 column (< 640 px content width).
- Camera: three zones → stacked (< 880 px).
- IMU: two zones → stacked (< 720 px).
- Artifact Review: two panels → stacked (< 720 px).
- Reports / Export: overview cards → 1 column (< 560 px).

## Long-value safety

- Dataset first/last frame paths, IMU artifact output paths: clipped with
  full-value tooltips (`draw_value_ellipsized`).
- Recent-path combo entries and config-candidate list rows: full-value hover
  tooltips (rows clip inside their boxes).
- Camera workflow "next steps" lines wrap inside the status column.

## Inspection tooling (Xvfb)

`mscal-gui` gained visual-inspection arguments (defaults unchanged; headless
smoke behavior unaffected):

- `--window-size <WxH>` — window size override (narrow-viewport capture),
- `--start-page <home|camera|imu|artifact|reports>` — open a specific page,
- `--screenshot <path>` — with `--smoke-render-frames N`, saves the final
  frame as PNG (`glReadPixels` + `save_rgb_frame_png` in
  `gui/workbench/frame_capture.{hpp,cpp}`, OpenCV encoder already linked).

Screenshots are inspection artifacts only and are never committed.

## Validation actually performed

- desktop-dev build clean.
- Xvfb screenshot inspection (1280x800): Home, Camera, IMU, Artifact Review
  (loaded `camera_calibrate_minimal`, `passed` pill badge visible),
  Reports / Export — all render with the new visual system, ASCII stepper,
  gated buttons, and no `?` glyph boxes.
- Xvfb narrow inspection (640x900): Home and Camera stack to one usable
  column; the stepper wraps.
- `e2e_native_gui_visual_polish` plus the existing gui/native_gui suites and
  the full system-deps baseline (results in the wave report).

## Pending / limitations

- Real native-dialog interaction validation remains pending (no
  display-enabled portal session on this host) — unchanged from M6j6.
  **Update (M6j9):** completed and passing on a real display-enabled portal
  session; see [M6j9 §6](m6j9_phase1_gui_final_validation.md).
- Screenshot capture reads the back buffer of the final smoke frame; it is a
  smoke-path feature, not an interactive one.
- Two pre-existing desktop-dev full-suite unit failures
  (`unit_artifact_residual_discovery`, `unit_camera_calibration_report_loader`)
  are unrelated to this wave (example-bundle contents changed in `2a35a28`).
  **Update (M6j8):** both fixed; the desktop-dev suite is back to 100/100.
