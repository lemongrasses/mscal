# M8e Guided GUI live capture integration

Wave: M8e

Title: Guided GUI live capture integration

Type: Native GUI integration, fake-source capture, recording control,
monitoring, and replay handoff

Base branch: wave/m8d-live-imu-recording-pipeline

Base commit: 0424116b6d065acf19f38f6ebf42f89473cf4600

Create branch: wave/m8e-guided-gui-live-capture-integration

Objective:

Integrate the M8b-M8d live-source contracts and recording pipelines into
the existing guided Camera and IMU GUI workflows: capability-aware Live
source selection, non-blocking lifecycle controls driven by deterministic
fake backends, live monitoring counters, and automatic handoff into the
existing finite-dataset workflows on successful finalization. No real
hardware backend.

Required changes:

1. Add `kLiveCameraFakes`/`kLiveImuFakes` capability constants
   (`core/.../capability_registry.hpp`), enabled whenever `MSCAL_WITH_GUI`
   is on (fakes are a small always-buildable library, not a new vcpkg
   dependency). Gate Live source options with the existing
   `draw_action_button` disabled+tooltip pattern (same as
   `native_file_dialog`), never presenting a fake as real hardware.
2. Extend `GuidedCameraWorkflowState`/`ManagedCameraWorkspace` and
   `GuidedImuWorkflowState`/`ManagedImuWorkspace` (additive fields only):
   a `live_camera_fake_profile`/`live_imu_fake_profile` string
   (`normal|disconnect|overflow`), a `data_source_type` value
   `"live_camera"`/`"live_imu"` alongside the existing values, and a
   `.recording` workspace path (`.../camera/recording`,
   `.../imu/recording`) mirroring the existing subdirectory fields.
3. New `gui/workbench/camera_live_capture.hpp/.cpp` and
   `imu_live_capture.hpp/.cpp`: own a `FakeLiveCameraSource`/
   `CameraRecordingSession` (resp. IMU) behind Configure/Open/Start
   Recording/Stop Recording/Reset controls. All calls are non-blocking from
   the render loop's perspective except `stop_and_finalize()`, which is a
   user-initiated bounded drain-and-join, not a per-frame call. Display
   lifecycle state (the M8b 8-state machine), recording state
   (Idle/Recording/Finalized/Partial/Failed), duration, and the full M8b/c/d
   counters (received, accepted, overflow/invalid rejected, written,
   sequence gaps, backend drops, timestamp anomalies/repairs, preview
   published/replaced). Provide three deterministic fake profiles: normal
   (clean finite capture), disconnect (backend Error mid-capture -> partial
   recording), overflow (queue overflow before a writer attaches ->
   demonstrates recording loss independent of preview). Preview is
   metadata-only (dimensions/format/seq for Camera; rolling six-axis values
   for IMU) polled from `preview_slot()`/`advisory_slot()` once per frame —
   no new texture-upload pipeline, no Allan/target-detection/provisional
   calibration logic.
4. Wire a third Camera source-type option ("Live Camera (fake)") into
   `camera_data_source_panel.cpp` and a second IMU source-type option
   ("Live IMU (fake)") into `imu_raw_preview.cpp`. While selected, render
   the live capture section instead of the file/CSV controls. On successful
   finalization: Camera calls the existing `scan_camera_dataset` path
   (extended with an optional sidecar-timestamp overload, default args
   preserve today's behavior) pointed at the recording's `images/` +
   `timestamps.csv`, and flips `data_source_type` back to `"image_folder"`;
   IMU calls the existing `preload_imu_data_source()` on the recording's
   `imu.csv` and flips `data_source_type` back to `"csv"`. Both continue
   into the existing Detect/Preflight/Calibrate or Calibrate/Allan flow
   unchanged; neither auto-runs calibration. Partial/Failed recordings
   display their status/error and are never handed off or overwritten.
5. Persist only `data_source_type`, `live_camera_fake_profile` /
   `live_imu_fake_profile` as additive optional session fields
   (`session_file_loader.cpp`/`session_file_writer.cpp`); never persist
   runtime lifecycle/thread state. On session reload, the live controller
   always starts torn down (Unconfigured, no thread) regardless of what
   `data_source_type` was saved.
6. `gui/workbench/CMakeLists.txt`: link `mscal::sources::live_common`,
   `mscal::sources::live_fakes`, `mscal::sources::live_recording` into
   `mscal_gui_workbench`; add the new source files.
7. `apps/mscal_gui/main.cpp`: add `--smoke-exit-after-live-camera-record`
   and `--smoke-exit-after-live-imu-record` (in-process fake capture +
   manifest check, before any GLFW call, following the existing
   `--smoke-exit-after-imu-calibrate` shape) plus `--guided-camera-source
   live_camera` / `--guided-imu-source live_imu` and
   `--live-capture-autorun <count>` preload flags so Xvfb screenshot runs
   can reach a Finalized state deterministically without manual timing.
8. Tests: pure-logic unit tests for both controllers (configure/open/
   start/stop/reset, snapshot fields, all three fake profiles, idempotent
   stop, reset-after-error) following the existing guided-workflow test
   pattern (no ImGui); extend `test_session_file_loader.cpp`/
   `test_session_file_writer.cpp` for the new fields and safe-reload
   behavior; a new `tests/e2e/e2e_native_gui_live_capture_integration.py`
   following `e2e_native_gui_xvfb_smoke.py`'s shape (headless smoke-flag
   checks always; an Xvfb `--smoke-render-frames` pass skipped when
   `xvfb-run`/the GUI binary are unavailable).
9. Docs: create
   `docs/manual_validation/runs/m8e_guided_gui_live_capture_integration.md`;
   update `docs/architecture/live_source_architecture.md` (mark M8e done),
   `docs/native_gui_workbench.md`, and the Phase 1 operator guide.

Non-goals:

- No real Camera/IMU backend, device discovery, vendor SDK/serial/UDP/video
  integration.
- No PTP/Camera-IMU synchronization or calibration, no stereo/multi-camera.
- No provisional Camera calibration, no online Allan calculation, no live
  target detection or M7b artifact generation.
- No detector, solver, CLI, artifact-schema, or recording-schema changes.
- No broad GUI redesign; no removal of existing file-based Guided/Advanced
  workflows, import-existing behavior, session persistence, M6j10 scaling,
  or M7a/M7b diagnostics.
- No push.

Acceptance criteria:

- Camera and IMU Guided workflows expose capability-aware Live options
  (disabled+tooltip when unavailable, honestly labeled as a fake/test
  source when available).
- Fake Camera/IMU capture can be configured, opened, started, and stopped
  from the GUI; lifecycle, duration, counts, drops, timestamp anomalies,
  writer status, and finalization state are all visible.
- Preview stays independent of and unaffected by recording loss.
- A complete Camera recording hands off to the existing image-folder
  guided workflow; a complete IMU recording hands off to the existing CSV
  guided workflow; neither auto-runs calibration.
- Partial/failed recordings are never represented as complete or
  calibration-ready, and are never overwritten automatically.
- GUI render thread performs no blocking acquisition/recording work.
- Existing file workflows, M7 diagnostics, M6j10 scaling, path safety, and
  headless smoke behavior remain intact.
- Full desktop-dev and system-deps suites pass.
- Xvfb inspection covers Camera Live, IMU Live, a capturing/complete state,
  a partial/error state, post-finalize handoff, and the 640px narrow
  layout.
- No generated recordings, screenshots, `imgui.ini`, literal `./~`, build
  outputs, or local settings committed. Clean tree after commit.

Special repository state:

- Verify the clean base is `wave/m8d-live-imu-recording-pipeline` at
  `0424116b6d065acf19f38f6ebf42f89473cf4600`.
- Preserve M7a-M8d history without rebase, squash, or rewrite.
- Current baseline: desktop-dev 118/118, system-deps 100/100.
- Queue capacities, throughput, and stop timeout remain provisional.
- Inspect any repository-local `./~` before removal; never `rm -rf ~`.

Additional validation:

- Run `bash scripts/check_env.sh` and `cmake --build build/desktop-dev`.
- Run focused tests: live Camera/IMU contracts and fakes, Camera/IMU
  recording sessions, the new controller unit tests, session
  loader/writer, guided Camera/IMU regressions, headless smoke.
- Run `ctest --test-dir build/desktop-dev --output-on-failure` and
  `bash scripts/build_and_test.sh system-deps`.
- Use `xvfb-run` + `--smoke-render-frames`/`--screenshot` for the required
  GUI states; keep all runtime recordings/screenshots outside the repo.
- Repeat focused lifecycle/capture tests enough to detect thread or
  shutdown flakes.

Commit title:

gui: integrate guided live capture workflows
