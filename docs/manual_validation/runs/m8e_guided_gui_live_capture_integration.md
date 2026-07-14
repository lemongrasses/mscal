# M8e guided GUI live capture integration

Wires the M8b–M8d live-source contracts and recording pipelines into the
existing guided Camera and IMU GUI workflows: capability-aware Live source
selection, non-blocking lifecycle controls driven by deterministic fake
backends, live monitoring counters, and automatic handoff into the existing
finite-dataset workflows on successful finalization. No real Camera or IMU
backend was added.

## Implemented behavior

- **Capability gating**: `kLiveCameraFakes`/`kLiveImuFakes` capability
  constants, enabled whenever `MSCAL_WITH_GUI` is on. The Guided source-type
  combo uses the existing `draw_action_button` disabled+tooltip idiom
  (same as `native_file_dialog`) when unavailable; the available control is
  always labeled "(fake)"/"fake/test source" and never claims to operate
  real hardware.
- **Guided source-type integration**: Camera Guided mode gained a third
  `data_source_type` value (`"live_camera"`); IMU Guided mode gained a
  `data_source_type` field it did not have before (`"csv"` | `"live_imu"`).
  Selecting Live swaps the file/CSV controls for a lifecycle + monitoring
  section (Configure/Open/Start Recording/Stop Recording/Reset, the full
  M8b 8-state lifecycle, `{Camera,Imu}RecordingState`, duration, and the
  complete M8b/c/d counter set). `ManagedCameraWorkspace`/
  `ManagedImuWorkspace` each gained a `.recording` field reusing the
  existing managed-workspace convention — no parallel workspace model.
- **Non-blocking design**: every per-frame GUI read is a cheap synchronized
  snapshot (`state()`, `stats()`, `preview_slot().take()`); Configure/Open/
  Start Recording never block. Stop Recording calls `stop_and_finalize()` —
  a bounded, user-initiated drain+join, not a per-frame call — deliberately
  *not* the synchronous CLI-execution-hook pattern the Detect/Calibrate
  buttons already use (which freezes the whole app for a subprocess's
  duration; live capture is open-ended and cannot use that pattern).
- **Three deterministic fake profiles**: normal (clean finalize),
  disconnect (backend Error mid-capture → Partial), overflow (recording
  queue overflow before the writer attaches, demonstrating recording loss
  independent of the still-flowing preview). All wall-clock-free.
- **Finalization handoff**: a complete Camera recording re-scans through
  the existing image-folder adapter (`scan_camera_dataset()` extended with
  an optional sidecar-timestamp overload; default args preserve all
  existing call sites' behavior) and flips back to `"image_folder"`; a
  complete IMU recording preloads through the existing CSV path
  (`preload_imu_data_source()`) and flips back to `"csv"`. Neither
  auto-runs calibration. Partial/failed recordings show status + error and
  are never handed off or overwritten.
- **Session persistence**: `live_camera_fake_profile`/
  `live_imu_fake_profile` (additive, default `"normal"`) plus IMU's new
  `data_source_type`, using the existing default-when-absent parse pattern
  so legacy session files load unchanged. The live controller is a
  separate, non-serialized runtime singleton, so a reloaded session always
  starts torn down regardless of its saved `data_source_type`.
- **Headless + Xvfb validation hooks**: `--smoke-exit-after-live-camera-
  record` / `--smoke-exit-after-live-imu-record` (in-process fake capture +
  manifest check, no subprocess, no display, before any GLFW call) plus
  `--guided-camera-source-type` / `--guided-imu-source-type` +
  `--live-capture-autorun` (deterministic Configure→Open→Start→wait→Stop
  sequence before the first render frame, for reproducible screenshots).

## Tests added

- `unit_camera_live_capture` / `unit_imu_live_capture` — pure-logic
  coverage (no ImGui) of both controllers via `camera_live_capture_autorun`/
  `imu_live_capture_autorun`: normal profile reaches Finalized with exact
  counters; disconnect profile reaches Partial with exactly half the
  script's samples/frames written; overflow profile reaches Finalized with
  `recording_rejected_overflow > 0`, `frames_written/rows_written <
  received_from_backend`, and `preview_published == received_from_backend`
  (preview/recording independence); directory-collision refusal on a
  second Configure/Open/Start at the same path; `Reset` tears down to
  `configured == false`.
- `test_session_file_writer.cpp` extended: round-trips
  `live_camera_fake_profile`/`live_imu_fake_profile` and the new IMU
  `data_source_type` through save → load, asserting both the emitted YAML
  keys and the parsed values.
- `e2e_native_gui_live_capture_integration.py`: headless smoke for both
  sensors across all three fake profiles (6 checks); an Xvfb
  `--live-capture-autorun` render-frame pass per sensor; a 640px
  narrow-layout pass with a live-source autorun handoff. Skips gracefully
  when the GUI binary isn't built or `xvfb-run` is unavailable.

No detector, calibration-math, CLI, or existing recording-schema behavior
was touched; `unit_camera_guided_workflow`, `unit_imu_guided_workflow`,
`unit_live_camera_recording[_replay]`, `unit_live_imu_recording[_replay]`,
and all M7 diagnostics tests pass unchanged.

## Xvfb visual inspection (manual)

Screenshots taken via `xvfb-run -a mscal-gui --window-size <WxH>
--start-page <page> --guided-<sensor>-source-type live_<sensor>
--live-capture-autorun --smoke-render-frames 3 --screenshot <path>.png`,
inspected directly:

1. **Camera Live, autorun to Finalized, handoff** (1280x800): Live Camera
   (fake) panel shows `Source state: capturing`, `Recording state:
   finalized`, 12/12 frames written, zero rejections, and — because
   `draw_camera_live_capture_section` returned `true` this frame — the
   Source type has already flipped to Image Folder with 12 frames loaded
   via `camera_image_folder`, `timestamp source: sidecar_csv`, correct
   frame path/timestamp, and Dataset Summary rate ≈ 30.3 Hz matching the
   fake's scripted 33 ms interval.
2. **IMU Live, autorun to Finalized, handoff** (1280x800): IMU Calibration
   page shows the Source/Mapping/Units/Preview steps all checked, CSV
   columns auto-mapped to the canonical `timestamp_ns/wx.../az` header, and
   the raw six-axis preview (with the M6j10 Shared/Per-axis toggle intact)
   plotting the recorded deterministic samples.
3. **Partial/error state, no handoff** (1280x800, disconnect profile):
   `Source state: error`, `Recording state: partial`, 6/12 frames written,
   "Recording partial - data preserved for inspection, not handed off
   automatically", and the Camera Calibration page still shows "No dataset
   loaded" (Image Folder, unselected) — confirming a Partial recording is
   never auto-loaded.
4. **640px narrow layout** with an IMU Live autorun handoff: sidebar +
   single-column stacked layout (existing M6j5/M6j7 narrow-viewport
   fallback), with the same correct post-handoff CSV mapping state.

One real bug was caught and fixed during this pass: the first draft used
`draw_key_value()` (a fixed-110px-column helper meant for short labels) for
long labels like "Queue accepted/rejected", causing label/value text
overlap; fixed by switching those rows to plain `ImGui::Text("%s: %s", ...)`
calls. A second issue — Unicode em dashes (`—`) in a few status strings
rendered as `?` glyphs (the app's ImGui font has no glyph for it, matching
this repo's existing ASCII-only glyph policy, `e2e_native_gui_visual_polish
.py`'s `check_glyph_policy()`) — was caught by that existing e2e test and
fixed by using ASCII hyphens throughout the new files.

## Validation record

Observed on 2026-07-15:

- `bash scripts/check_env.sh`: 14 OK, 0 WARN, 0 FAIL.
- `cmake --build build/desktop-dev`: clean, no new warnings.
- `ctest -L live_source` (all M8b–M8e suites): 13/13 passed and repeated
  30× (`--repeat until-fail:30`) with no thread-lifecycle flakes.
- `e2e_native_gui_live_capture_integration.py` run standalone 5× in a row:
  9/9 checks passed every time, no flakes.
- `ctest --test-dir build/desktop-dev --output-on-failure`: 121/121 passed
  (118 baseline + 3 new: `unit_camera_live_capture`, `unit_imu_live_capture`,
  `e2e_native_gui_live_capture_integration`).
- `bash scripts/build_and_test.sh system-deps`: 101/101 passed (100
  baseline + 1; the new e2e test gracefully skips since `MSCAL_WITH_GUI` is
  off in this preset and reports 0/pass rather than failing).
- `e2e_native_gui_visual_polish.py` (pre-existing glyph-policy /
  static-analysis test): passed after the ASCII-hyphen fix above.

## Policy values still awaiting real hardware validation

- Recording queue capacities (Camera 64 frames / IMU 4096 samples default
  for the fake-driven GUI panels; 16384 for IMU is the M8b library
  default used directly by `sources/live_fakes` consumers outside the
  GUI).
- The M8a 5 s acquisition stop timeout: still unimplemented/unvalidated
  (concerns real device reads, M8f/M8g).
- Any UI pacing/throughput assumptions: the fakes are wall-clock-free and
  finish essentially instantly regardless of scripted frame/sample
  interval, which is correct and expected for a deterministic test source
  but is not representative of real capture latency.

## M8f/M8g boundary

- M8f: first real Camera backend (category TBD then), gated by a new
  `MSCAL_WITH_*` + vcpkg feature + `live_camera_backend` capability string,
  wired into the same Guided source-type seam this wave built.
- M8g: first real IMU backend (same rules), `live_imu_backend` capability.
- No real backend, device discovery, vendor SDK/serial/UDP integration,
  PTP/Camera-IMU synchronization, provisional Camera calibration, online
  Allan calculation, or GUI redesign happened in M8e.
