Wave: M6j7
Title: Global visual polish pass
Type: GUI UX and visual refinement

Base branch: chore/agent-workflow-contract-v2
Base commit: 712feec
Create branch: wave/phase1-m6j7-global-visual-polish

Objective:

Polish the existing fixed-layout native GUI so it has consistent visual
hierarchy, spacing, readability, responsive behavior, navigation feedback,
status presentation, and desktop-application usability across Home, Camera,
IMU, Artifact Review, and Reports / Export.

Required changes:

- Refine shared typography, spacing, cards, buttons, disabled controls,
  tooltips, badges, status text, and key-value presentation through the
  existing shared UI helper layer (`gui/workbench/ui_util.*`).
- Improve sidebar active, hover, pressed, alignment, and readability states.
- Polish all five main pages without changing workflow behavior.
- Add readable text-based status badges that do not rely only on color.
- Ensure blocked actions explain their prerequisites through tooltips or
  adjacent status text.
- Replace unsupported or unreliable stepper glyphs with safe text-compatible
  presentation.
- Remove stale File/View menu items related to old docking, floating panels,
  tabs, or obsolete placeholders.
- Add a deterministic narrow-viewport fallback using stacked or
  reduced-column layouts.
- Prevent long paths, filenames, sensor IDs, and messages from breaking
  layouts; use wrapping, clipping, or full-value tooltips as appropriate.
- Preserve all M6j4 navigation behavior (fixed sidebar, `active_mode` single
  source of truth, one-shot `pending_mode`) and M6j6 native path-picker
  behavior (editable fields, Browse…, Use Default, normalization, headless
  safety).
- Add or update focused regression tests.

Non-goals:

- No calibration-math, CLI, artifact-schema, manifest-schema, session-schema,
  path-semantics, or native-dialog backend changes.
- No docking, floating workflow windows, main tab bar, or `imgui.ini`.
- No async execution, progress system, cancellation, streaming, stereo,
  multi-camera, extrinsics, or M7 work.
- No broad GUI architecture rewrite or unrelated cleanup.

Acceptance criteria:

- All major pages use a cohesive shared visual system.
- Sidebar navigation remains fixed and `active_mode` remains the single
  source of truth; `pending_mode` remains one-shot.
- Narrow layouts remain usable.
- Stepper presentation is font-safe.
- Disabled workflow actions provide useful explanations.
- Status badges include readable text.
- Long values do not destroy page layout.
- M6j6 path pickers and headless behavior remain intact.
- Relevant focused tests and full `system-deps` pass.
- Desktop GUI build and relevant GUI tests pass.
- Available Xvfb pages and narrow viewport are visually inspected.
- No generated outputs, screenshots, `imgui.ini`, literal `./~`, local
  settings, or unrelated files are committed.

Special repository state:

- Verify the clean base is `712feec`.
- Preserve existing commits `e1dab5c` and `712feec`; do not rewrite history.
- Inspect any repository-local literal `./~` before removing it, and never
  execute `rm -rf ~`.
- Real native-dialog interaction validation may remain documented as pending
  when no display-enabled portal session is available.

Additional validation:

```bash
cmake --build build/desktop-dev
ctest --test-dir build/desktop-dev --output-on-failure -R "native_gui|gui"
ctest --test-dir build/system-deps --output-on-failure -R "visual_polish|native_gui|gui"
```

Xvfb render smoke plus screenshot inspection of every page and a narrow
viewport, when a virtual display is available.

Documentation:

Create `docs/manual_validation/runs/m6j7_global_visual_polish.md` recording
the shared visual system, per-page polish, narrow-viewport fallback, glyph
policy, menu cleanup, validation actually performed, and pending manual
validation.

Commit title: gui: polish native workbench visuals
