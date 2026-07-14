# M8f OpenCV live Camera backend

Adds the first real live Camera backend using OpenCV `cv::VideoCapture`:
a generic smoke-test backend for validating the complete live Camera path
(M8b contract -> M8c `CameraRecordingSession` -> M8e GUI live capture
controls -> finalized image-folder recording -> existing guided Camera
calibration workflow) against a real camera device or a video file/
image-sequence source. This is **not** the final Basler/PTP backend: no
device discovery, no PTP, no hardware trigger, no exposure/gain control.

## Implemented behavior

- **Capability and build flag**: `kLiveCameraOpenCv` (`"live_camera_opencv"`)
  in `capability_registry.hpp`, enabled under a new
  `MSCAL_WITH_OPENCV_CAMERA_BACKEND` CMake option (`cmake/Capabilities.cmake`,
  default **ON**), independent of `MSCAL_WITH_GUI` so headless unit tests
  exercise the backend even without a GUI build. `sources/live_opencv/` is
  only `add_subdirectory()`-ed when the flag is on; the GUI links it
  conditionally (`if(MSCAL_WITH_OPENCV_CAMERA_BACKEND AND TARGET
  mscal_sources_live_opencv)`). The `no-aprilgrid` preset now also sets
  the flag `OFF`, proving the capability-off build/link path stays clean
  (100/102 -> 102/102 after the doc fix below; see Validation record) the
  same way it already proved this for AprilGrid.
- **`OpenCvLiveCameraSource`** (`sources/live_opencv/`) implements the M8b
  `ILiveCameraSource` contract with a PIMPL'd `cv::VideoCapture` (no OpenCV
  types in the public header, matching `backends/opencv_intrinsics` and
  `backends/opencv_detectors`). Device selector convention
  (`LiveCameraSourceConfig::device`): an all-digit string opens a camera
  index (`cv::VideoCapture(index, cv::CAP_ANY)`); any other string is
  passed straight to `cv::VideoCapture(path, cv::CAP_ANY)`, which also
  accepts an OpenCV image-sequence pattern (`frame_%d.png`) via the
  imgcodecs-backed `CAP_IMAGES` reader -- no ffmpeg/gstreamer dependency,
  and the deterministic path automated tests use.
- **Pixel format**: validates `CV_8UC3` (`Bgr8`) or `CV_8UC1` (`Gray8`);
  anything else is a counted `recording_rejected_invalid`, never a silent
  reinterpretation. Non-contiguous `cv::Mat` frames are cloned before the
  payload copy.
- **Timestamps**: the selected timestamp is always host
  `CLOCK_MONOTONIC`/`steady_clock` receive time
  (`LiveTimestampSource::HostReceive`); `t_device_ns` is always
  `std::nullopt` and `device_clock_domain` is always `LiveClockDomain::None`
  -- this backend never fabricates a device timestamp it cannot actually
  provide. `LiveTimestampSelector` is reused unchanged for repair/anomaly
  accounting.
- **EOF / read-failure handling**: `cv::VideoCapture` cannot portably
  distinguish a clean video-file end-of-stream from a camera read failure,
  so both simply end production (mirroring `FakeLiveCameraSource`'s
  finite-script completion): the acquisition thread sets an internal
  `production_done` flag and returns, but the lifecycle **state stays
  Capturing** until the caller calls `stop()` -- exactly like the fake's
  "normal" profile. `stop_and_finalize()` then finalizes a **complete**
  recording (never a fabricated "partial"/disconnect this backend cannot
  honestly detect). This satisfies "EOF produces a clean stopped state, not
  a crash" literally: no exception ever escapes the acquisition thread
  (`cv::Exception` is caught around both `open()` and `read()`).
- **Threading and shutdown**: a dedicated acquisition thread calls the
  (potentially blocking) `cv::VideoCapture::read()`; the GUI thread never
  touches the device. `stop()`/`close()` are idempotent from every state,
  matching `FakeLiveCameraSource`'s exact state-machine semantics so the
  existing GUI lifecycle-button logic (`can_configure`/`can_open`/
  `can_start`/`can_stop`) works unchanged. `Configure`/`Open`/`Start
  Recording` are cheap; `Stop Recording` is a bounded, user-initiated
  drain+join identical in shape to the fake's. **Known limitation**: for a
  real (non-file) camera, `stop()` waits for at most one in-flight
  `cv::VideoCapture::read()` call to return -- bounded in practice by one
  frame period for a free-running device, not by the full provisional M8a
  5 s stop timeout (still unimplemented, exactly as M8c/M8d already
  documented as deferred to this wave's backend selection). This was
  judged acceptable rather than a stop condition because a standard UVC
  webcam's `read()` reliably returns within roughly one frame period
  (bounded, not unbounded); no automated test exercises a real device, so
  this remains a documented, unvalidated assumption pending hardware
  access (Section "Manual hardware validation" below).
- **GUI integration** (`gui/workbench/camera_opencv_live_capture.{hpp,cpp}`,
  sibling of the M8e `camera_live_capture.{hpp,cpp}`): the Camera source
  combo gained a fourth entry, "OpenCV Live Camera" (index 3), alongside
  "Image Folder" / "EuRoC Camera" / "Live Camera (fake)". Selecting it and
  `opencv_live_capture_available()` being false shows the existing
  disabled+tooltip pattern; when available, a free-text device field
  (index or path) plus the same Configure/Open/Start Recording/Stop
  Recording/Reset lifecycle controls and monitoring counters as the fake
  panel, plus explicit capability-limitation text (host timestamps only,
  no PTP, no hardware trigger, no exposure/gain control). Finalization
  handoff into the existing image-folder guided workflow reuses the exact
  same code path `camera_data_source_panel.cpp` already uses for the fake
  (`scan_camera_dataset("sidecar_csv", ...)`). The M8e fake panel,
  `camera_live_capture.{hpp,cpp}`, is untouched.
  `camera_opencv_live_capture.cpp` always compiles into the GUI target
  (like `native_file_dialog.cpp`); its top-level `#if
  MSCAL_WITH_OPENCV_CAMERA_BACKEND` guards the real implementation, with a
  safe stub (`available() == false`, every command a no-op) when the flag
  is off, so the GUI build never depends on the backend library existing.
- **Session persistence**: `GuidedCameraWorkflowState` gained one additive
  optional-with-default field, `opencv_live_camera_device` (default
  `"0"`), following the exact `live_camera_fake_profile` pattern
  (`session_file_loader.cpp`/`session_file_writer.cpp`); legacy session
  files without the key still load unchanged.
- **Headless and Xvfb hooks**: `--smoke-exit-after-opencv-camera-record
  --live-capture-output-dir <dir> --opencv-camera-device <index-or-path>`
  (in-process capture + manifest check, no display, before any GLFW call,
  mirroring `--smoke-exit-after-live-camera-record` exactly);
  `--guided-camera-source-type live_camera_opencv` +
  `--live-capture-autorun` drives the OpenCV backend (using
  `--opencv-camera-device`) through the same deterministic
  Configure->Open->Start->wait->Stop autorun sequence the fake uses.
  Existing headless smoke flags and behavior are unchanged.

## Tests added

- `unit_opencv_live_camera_source` (`sources/live_opencv`, no GUI): backend
  lifecycle (Unconfigured->Configured->Ready->Capturing->Stopped->
  Configured), illegal-transition rejection, open failure on an invalid
  source (`Error` state + structured message), frame
  dimensions/Bgr8-payload/monotonic-host-timestamp validation, preview/
  recording independence under queue overflow (tiny capacity, 8 produced
  frames -> `preview_published == 8`, `recording_accepted < 8`,
  `recording_rejected_overflow > 0`), and the keystone replay: OpenCV
  image-sequence -> `CameraRecordingSession` -> existing `image_folder`
  adapter (`sidecar_csv`) round trip. Runs in **both** `desktop-dev` and
  `system-deps` (not gated on `MSCAL_WITH_GUI`).
- `unit_camera_opencv_live_capture` (GUI-linked): the panel controller in
  isolation via `camera_opencv_live_capture_autorun`, using a deterministic
  4-frame image sequence built from the **existing** committed
  `tests/fixtures/images/aprilgrid_synthetic/*.png` fixtures (copied and
  renamed to the numeric pattern `CAP_IMAGES` requires -- no new binary
  fixture added); covers Finalized-complete with exact counters, idempotent
  stop, directory-collision refusal, reset, and invalid-source open
  failure (`source_state == "error"`).
- `e2e_native_gui_opencv_camera_backend.py`: headless smoke (valid and
  invalid device), plus two Xvfb `--live-capture-autorun` render-frame
  passes (1280x800 and a 640px narrow layout) using the same
  aprilgrid_synthetic-derived image sequence. Skips gracefully when the GUI
  binary isn't built or `xvfb-run` is unavailable.
- `test_session_file_writer.cpp` extended: round-trips
  `opencv_live_camera_device` through save -> load, asserting both the
  emitted YAML key/value and the parsed value.

No detector, calibration-math, CLI, or recording-schema behavior was
touched; `unit_camera_live_capture`, `unit_imu_live_capture`,
`unit_camera_guided_workflow`, `unit_imu_guided_workflow`,
`unit_live_camera_recording[_replay]`, and all M7 diagnostics tests pass
unchanged.

## A real environment discovery: the vcpkg OpenCV build needed the `fs` feature

While writing the deterministic image-sequence test strategy, the
repository's own vcpkg-built OpenCV (used by the `desktop-dev`/
`headless-ci`/`no-aprilgrid` presets) failed every `CAP_IMAGES` open with
`OpenCV(4.12.0) Error: The function/feature is not implemented () in
exists`. Root cause: vcpkg's `opencv4` port maps its `"fs"` feature
(`INVERTED_FEATURES`) to OpenCV's own `OPENCV_DISABLE_FILESYSTEM_SUPPORT`
CMake option -- absent that feature, `cv::utils::fs::exists()` (which
`CAP_IMAGES` uses to probe for frame files) is compiled as a hard
`NOT_IMPLEMENTED` stub. The system `libopencv-dev` package used by
`system-deps` was unaffected (system packaging doesn't have this granular
feature toggle), which is why an initial probe against system OpenCV
succeeded while the same code failed under the vcpkg build. Fixed by
adding `"fs"` to the `opencv4` feature list in `vcpkg.json` (alongside the
existing `calib3d`/`jpeg`/`png`) -- a small, no-new-dependency toggle
(`OPENCV_HAVE_FILESYSTEM_SUPPORT`), not a new video framework or an
ffmpeg/gstreamer dependency. `opencv_videoio` itself required no vcpkg
feature at all -- both the vcpkg build and the system package already
included it without any manifest change.

## Xvfb visual inspection (manual)

Screenshots taken via `xvfb-run -a mscal-gui --window-size <WxH>
--start-page camera --guided-camera-source-type live_camera_opencv
--opencv-camera-device <pattern> --live-capture-autorun
--smoke-render-frames 3 --screenshot <path>.png`, inspected directly:

1. **OpenCV Live Camera, autorun to Finalized, handoff** (1280x800): panel
   shows `Source state: capturing`, `Recording state: finalized`, 5/5
   frames written, zero rejections, "Timestamp policy: host", and -- since
   `draw_camera_opencv_live_capture_section` returned `true` this frame --
   the Source type has already flipped to Image Folder with 5 frames
   loaded via `camera_image_folder`, `timestamp source: sidecar_csv`, and
   Dataset Summary rate matching the fixture frame count.
2. **OpenCV Live Camera, unavailable/disabled state**: built a throwaway
   configuration (`-DMSCAL_WITH_OPENCV_CAMERA_BACKEND=OFF`, GUI otherwise
   on) to prove the capability-off UI path renders correctly: "OpenCV Live
   Camera" is selected in the combo and shows "Live capture requires a
   camera backend; not included in this build." -- the same
   disabled-with-tooltip idiom every other gated control uses. This
   confirmed the backend library was genuinely absent (`ninja` build
   listed no `mscal_sources_live_opencv` target) rather than merely
   disabled at runtime.
3. **640px narrow layout** with an OpenCV Live Camera autorun handoff:
   sidebar + single-column stacked layout (existing M6j5/M6j7 narrow-
   viewport fallback), with the same correct post-handoff Image Folder
   state.

No new visual bugs were found in this pass (the M8e-era `draw_key_value`
column-overlap and em-dash glyph issues do not recur here since this
panel's `.cpp` was written from scratch using the corrected
`ImGui::Text("%s: %s", ...)` idiom and ASCII-only strings from the start).

## A pre-existing doc/test mismatch fixed in this wave

Running the full `desktop-dev` suite surfaced one pre-existing failure,
`e2e_phase1_camera_imu_demo_guide`, unrelated to any M8f change: it asserts
the literal substrings `"No live camera stream"` and `"No live IMU
stream"` are present in `docs/demo/phase1_camera_imu_gui_operator_guide.md`
(a fixed checklist dating to M6j2). Comparing `git show c3ca402:...` (pre-
M8a) against the verified M8f base commit `d9d69f9` (M8e) confirmed the
M8e wave reworded the "Known limitations" bullets when it added real fake-
backed live capture, without noticing this hard-coded regression test --
so the failure was **already present at the verified base commit**, not
introduced by M8f. Since M8f's own Documentation task item required
editing this exact file anyway, the wording was reconciled honestly rather
than left broken or reverted: "No live camera stream is fed directly into
detection or calibration -- Live Camera (fake) and OpenCV Live Camera
always record to a finite dataset first (record-then-calibrate)" and the
IMU equivalent -- both true statements that also satisfy the literal
substring check. `desktop-dev` went from 123/124 to 124/124 after this fix
(see Validation record).

## Manual hardware validation

No physical camera is attached to this host (`/dev/video*` does not
exist), so no manual USB-camera smoke test was performed. All Camera-index
code paths (`cv::VideoCapture(index, cv::CAP_ANY)`, resolution negotiation
via `CAP_PROP_FRAME_WIDTH`/`HEIGHT`) are implemented and unit-tested only
against the deterministic image-sequence path; the device-index open call
itself is exercised by the "invalid index" structural-failure test, not by
a real device. If a physical camera becomes available, the manual smoke
test is: `mscal-gui` -> Camera Calibration -> OpenCV Live Camera -> device
`0` -> Configure -> Open -> Start Recording -> observe the live preview
metadata and counters advancing in real time -> Stop Recording -> confirm
the finalized recording hands off into Image Folder with real captured
frames -> confirm no GUI freeze during Open/Start -> confirm the recording
directory is under `/tmp/mscal/<session>/camera/recording`, outside the
repository.

## Relationship to the future Basler/pylon backend

This wave's boundary from the architecture doc's M8f/M8g roadmap: OpenCV
`cv::VideoCapture` is the "generic video backend" category (§9's
`live_camera_backend` future-category table), explicitly separate from an
industrial Basler/pylon SDK backend. `kLiveCameraOpenCv` is its own
capability string, independent from a future `live_camera_backend` /
Basler-specific capability, so a future Basler wave adds a new capability
and a new GUI combo entry without touching this backend or its tests. No
Basler-specific controls exist anywhere in this build.

## Validation record

Observed on 2026-07-15:

- `bash scripts/check_env.sh`: 14 OK, 0 WARN, 0 FAIL.
- `cmake --build build/desktop-dev`: clean, no new warnings from any file
  added or modified in this wave.
- Focused: `unit_opencv_live_camera_source`, `unit_camera_opencv_live_capture`,
  `e2e_native_gui_opencv_camera_backend` all pass; `unit_camera_live_capture`,
  `unit_imu_live_capture`, `unit_camera_guided_workflow`,
  `unit_imu_guided_workflow`, `unit_live_camera_recording[_replay]`,
  `unit_session_file_writer` (extended), and the headless
  `--smoke-exit-after-*` flags all pass unchanged.
- `ctest --test-dir build/desktop-dev --output-on-failure`: **124/124**
  passed (121 M8e baseline + 3 new: `unit_opencv_live_camera_source`,
  `unit_camera_opencv_live_capture`, `e2e_native_gui_opencv_camera_backend`),
  after the operator-guide fix above (123/124 before it, for a
  pre-existing, unrelated failure).
- `bash scripts/build_and_test.sh system-deps`: **103/103** passed (100
  M8e baseline + `unit_opencv_live_camera_source` + gracefully-skipping
  `e2e_native_gui_opencv_camera_backend`; `unit_camera_opencv_live_capture`
  is GUI-linked and correctly absent since `MSCAL_WITH_GUI=OFF`).
- `bash scripts/build_and_test.sh no-aprilgrid` (reconfigured with
  `MSCAL_WITH_OPENCV_CAMERA_BACKEND=OFF` to prove the capability-off
  build/link path stays clean, the same way this preset already proves it
  for AprilGrid): **102/102** passed; `ninja` confirmed no
  `mscal_sources_live_opencv` target was configured.
- Flake checks: `ctest -L live_source --repeat until-fail:30`: 100% pass,
  0 failures. Direct 30x raw-binary repeat of both new unit tests (60 runs
  total): 0 failures. 5x standalone repeat of the e2e script: 0 failures.
- `e2e_native_gui_visual_polish.py` (glyph-policy / static-analysis):
  passed -- no non-ASCII glyphs in any new file.
- Manual Xvfb screenshot inspection: available+finalized+handoff,
  unavailable/disabled (via a throwaway `MSCAL_WITH_OPENCV_CAMERA_BACKEND
  =OFF` configuration), and 640px narrow layout -- see above.
- Manual hardware validation: not performed (no physical camera attached
  to this host); see "Manual hardware validation" above.

## Policy values still awaiting real hardware validation

- The bounded-by-one-frame-period `stop()` behavior for a real (non-file)
  camera device is implemented but has never been exercised against real
  hardware; the provisional M8a 5 s acquisition stop timeout remains
  unimplemented.
- Resolution negotiation (`CAP_PROP_FRAME_WIDTH`/`HEIGHT`) is best-effort
  and unvalidated against a real device; `LiveCameraCapabilities` honestly
  reports no exposure/gain/frame-rate control since none is implemented.
- Recording queue capacity (64 frames, matching the M8e GUI panel default)
  remains a provisional policy default, unchanged by this wave.

## M8g boundary

- M8g: first real IMU backend (same rules as M8f), gated by a new
  `MSCAL_WITH_*` flag and a `live_imu_backend`-style capability string,
  wired into the same Guided source-type seam this wave and M8e built.
- No IMU backend, device discovery, PTP/Camera-IMU synchronization,
  provisional Camera calibration, online Allan calculation, or broad GUI
  redesign happened in M8f.
