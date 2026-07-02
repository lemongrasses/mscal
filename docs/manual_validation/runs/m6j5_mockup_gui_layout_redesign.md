# M6j5 — mockup-driven GUI layout redesign

## 1. Branch / commit

- Branch: `wave/phase1-m6j5-mockup-gui-layout-redesign`
- Base: `wave/phase1-m6j4-fix-tab-switch-flicker` (`ea2585f`)

## 2. Scope

Redesign the native GUI workbench around the approved mockup-driven GUI layout
direction: a fixed application shell with left sidebar navigation, card-style
main content, workflow step indicators, and page layouts organized for
operators rather than debugging.

Behavior scope is layout-only:

- No calibration math changes.
- No artifact schema changes.
- No CLI behavior changes.
- Existing Camera, IMU, Artifact Review, and Reports / Export functionality
  and headless smoke arguments are preserved.

## 3. Visual design direction

- Fixed app shell: single fixed root window between the menu bar and the
  status bar; the root window and both shell columns are non-movable and
  non-resizable.
- Left sidebar navigation (180 px, dark background) with entries:
  - Home / Session
  - Camera Calibration
  - IMU Calibration
  - Artifact Review
  - Reports / Export
- Active navigation item is highlighted; clicking a sidebar entry updates the
  single `active_mode` state.
- Main content area fills the rest of the frame and is organized as
  card-style sections (`draw_section_card_begin/end`), with page titles and
  subtitles (`draw_page_title`), primary blue buttons
  (`draw_primary_button`), and workflow steppers (`draw_stepper`) from
  `gui/workbench/ui_util.cpp`.
- Global dark theme retained; `apps/mscal_gui/main.cpp` adds rounding and
  padding polish only.

Shell constraints preserved from M6j3/M6j4:

- no docking (`DockingEnable` is never set, no `DockSpace`),
- no floating workflow windows,
- no BeginTabBar for main workflow navigation,
- no ImGuiTabItemFlags_SetSelected for main workflow navigation,
- imgui.ini remains ignored (`io.IniFilename = nullptr`), so no layout
  persistence dependency,
- the fixed root window `##mscal_root` keeps
  `ImGuiWindowFlags_NoMove | NoResize | NoDocking | NoSavedSettings`.

## 4. Home / Session layout

Dashboard page with a 2×2 grid of workflow cards:

- Camera Calibration card (workflow text, status, "Open Camera Workflow"),
- IMU Calibration card ("Open IMU Workflow"),
- Artifact Review card ("Open Artifact Review"),
- Reports / Export card ("Open Reports / Export"),

followed by a "Current Session Summary" card with Camera / IMU status lines.
Advanced session save/load controls are not on Home; they live in a
collapsible "Advanced / Session File" section on the Artifact Review page.

## 5. Camera Calibration layout

Three-zone page under a title and a
`Data > Config > Detect > Coverage > Calibrate` stepper:

- Left column (340 px) — "Workflow Controls": Data Source,
  Sensor / Target Config, Target Detection, Target Observations,
  Calibration Run.
- Center column (flexible) — "Image Preview" with frame slider, target
  observation overlay, optional coverage grid, and the Coverage Guidance
  section.
- Right column — "Dataset Status": Dataset Summary and the numbered
  workflow progress list.

Command / log output remains inside collapsible headers within the
detection and calibration run sections.

## 6. IMU Calibration layout

Two-zone page under a title and a
`Data > Raw Preview > Calibrate > Allan Review` stepper:

- Left column (340 px) — "Workflow Controls": IMU Data Source,
  Dataset Summary, IMU Calibration Run, and the Allan Curve Review loader.
- Right column (flexible) — Raw Six-Axis Preview (gyro + accel plots),
  Gyroscope / Accelerometer Allan Deviation plots, and the Noise Summary
  table.

`draw_imu_allan_curve_preview_panel()` was split into
`draw_imu_allan_artifact_source_section()` (loader, left column) and
`draw_imu_allan_review_sections()` (plots + noise summary, right column);
the original combined entry point remains for compatibility.

## 7. Artifact Review layout

Two-zone page under a title:

- Left panel (340 px) — "Bundle Loader": artifact path input, Load button,
  sample buttons, recent paths, bundle contents table, and a collapsible
  "Advanced / Session File" section for session load/save.
- Right panel (flexible) — "Artifact Details": camera or IMU artifact
  summary (result, quality, residuals, report sections as before).

## 8. Reports / Export layout

Dashboard/export page under a title:

- "Workflow Overview" — side-by-side Camera and IMU status cards.
- "Artifact Summary" — camera and IMU artifact detail tables
  (path / type / sensor / report).
- "Export Summary Package" card — output directory input, primary
  "Generate Summary Package" button, and generated file list
  (`unified_calibration_manifest.yaml`, `unified_calibration_summary.md`).

## 9. Tab flicker remains fixed

The M6j4 flicker fix is preserved structurally: main navigation no longer
uses a tab bar at all. `active_mode` is the single source of truth;
`workbench_set_mode()` sets a one-shot `pending_mode` that `render_frame()`
consumes exactly once (`pending_mode.reset()`); sidebar clicks assign
`active_mode` directly. There is no per-frame selection forcing, so pages
are stable across switches.

## 10. Smoke / manual validation

Headless smokes (all passing after the redesign):

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui --smoke-exit
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --imu-data-source tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-data-source-format auto --smoke-exit-after-imu-load
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --open-artifacts examples/artifacts/camera_checkerboard_synthetic \
  --smoke-exit-after-load
xvfb-run -a ./build/desktop-dev/apps/mscal_gui/mscal-gui --smoke-render-frames 10
xvfb-run -a ./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --open-artifacts examples/artifacts/camera_checkerboard_synthetic \
  --smoke-render-frames 10
```

E2E / regression:

```bash
ctest --test-dir build/system-deps --output-on-failure -R native_gui_mockup_layout_redesign
ctest --test-dir build/system-deps --output-on-failure -R native_gui_fixed_layout_shell
ctest --test-dir build/system-deps --output-on-failure -R native_gui_fixed_layout_tab_switch
ctest --test-dir build/system-deps --output-on-failure -R native_gui
bash scripts/build_and_test.sh system-deps
```

Manual visual validation on a real display: performed only via Xvfb frame
rendering in this environment; interactive on-screen review (sidebar
clicking, card appearance, per-page zone proportions) was not performed and
should be done at the next opportunity with a physical display or VNC/WSLg.

## 11. Known limitations

- Xvfb render smoke exercises the Home and Artifact Review pages; Camera,
  IMU, and Reports pages compile and share the same layout primitives but
  were not frame-rendered headlessly (no CLI mode switch for them).
- Detector / calibration / imu-calibrate execution is still synchronous
  (blocking); no cancel/progress UI (unchanged, out of scope).
- Column widths are fixed values (340 px / 280 px), not user-resizable by
  design.
- The global theme remains dark; a full light theme was out of scope.
- Internal tabs for Result / Quality / Residuals / Report inside Artifact
  Details were not added; existing stacked sections are kept inside the
  right detail panel.

## 12. Suggested next wave

Interactive visual QA pass on a real display, then M7a1 — stereo /
multi-camera calibration design.
