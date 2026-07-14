```text
Wave: M8f
Title: OpenCV VideoCapture live Camera backend
Type: First real Camera backend, capture integration, recording validation, and GUI smoke support

Base branch: wave/m8e-guided-gui-live-capture-integration
Base commit: d9d69f9
Create branch: wave/m8f-opencv-camera-backend

Objective:

Add the first real live Camera backend using OpenCV VideoCapture: OpenCV
VideoCapture -> M8b live Camera contract -> M8c CameraRecordingSession -> M8e
GUI live capture controls -> finalized image-folder recording -> existing
guided Camera calibration workflow. Generic smoke-test backend, not the final
Basler/PTP backend. No precise hardware timestamping, PTP, trigger, or
industrial camera control claims.

Required changes:

1. Capability `kLiveCameraOpenCv` in capability_registry, gated behind a new
   `MSCAL_WITH_OPENCV_CAMERA_BACKEND` compile flag, using the OpenCV
   dependency already present in the repo (imgcodecs, used by live_recording).
   Must build in desktop-dev; gate cleanly (capability absent, tests/workflows
   still pass) if system-deps cannot support it.
2. `OpenCvLiveCameraSource` satisfying the M8b `ILiveCameraSource` contract:
   device index or video file path source URI, open/close/start/stop,
   lifecycle state, structured errors, stats, seq numbering, host monotonic
   receive timestamp, delivery to recording queue and preview/advisory slot.
   No device discovery.
3. Convert `cv::Mat` BGR frames to the live envelope: preserve width/height,
   use Bgr8, validate non-empty/continuous frames, immutable shared payload,
   structured errors on decode/capture failure, clean stopped/EOF state for
   video files (no crash).
4. Timestamps: host monotonic receive time is the selected source (reuse M8b
   `LiveTimestampSelector`); never claim device/PTP timestamps; preserve
   timestamp-source metadata; report anomalies if generated.
5. Dedicated acquisition thread (not GUI thread); bounded delivery to
   recording; preview independent of recording; idempotent stop/close;
   deterministic cleanup; no callbacks after shutdown; no thread leaks/UAF;
   safe destruction while stopped or capturing.
6. GUI: extend M8e Camera source combo with "OpenCV Live Camera", disabled
   with tooltip when capability absent; when available, manual source input
   (index or path), capability-limitation notes (host timestamps only, no
   PTP, no trigger, no exposure/gain unless implemented), reuse existing
   Configure/Open/Start/Stop/Reset lifecycle and recording/handoff pipeline.
   No Basler-specific controls. Preserve fake-backend behavior unchanged.
7. Bounded, noninteractive GUI test/inspection flags to drive the OpenCV
   backend against a video-file source (start page, source type, source URI,
   autorun N frames/EOF, stop+finalize, screenshot). Do not change existing
   headless smoke behavior.
8. Deterministic tests using a tiny generated/fixture video file (no physical
   camera required): lifecycle, invalid-source open failure, video-file
   capture into the recording queue, EOF handling, frame dims/Bgr8 payload,
   monotonic host timestamps, preview/recording independence, M8c
   finalization + image-folder replay, GUI option availability/disabled
   state, fake-backend regression, headless smoke noninteractive.
9. Documentation: create
   docs/manual_validation/runs/m8f_opencv_camera_backend.md; update
   docs/architecture/live_source_architecture.md (mark M8f complete only
   after validation passes),
   docs/native_gui_workbench.md, and
   docs/demo/phase1_camera_imu_gui_operator_guide.md. Cover purpose,
   supported source forms, limitations, timestamp semantics, no-PTP/trigger
   warning, GUI workflow, recording handoff, automated video-file validation,
   optional manual USB camera validation, relationship to future
   Basler/pylon backend.
10. Manual hardware validation if a physical camera is available on this
    host; otherwise document its absence honestly and rely on deterministic
    video-file validation.

Non-goals:

No Basler/pylon backend, no GStreamer/V4L2 backend, no device discovery, no
PTP implementation, no hardware trigger, no exposure/gain control unless
already safely available and trivial, no Camera-IMU sync/calibration, no
stereo/multi-camera, no live target detection, no M7b online preflight, no
provisional Camera calibration, no detector/calibration-math changes, no CLI
incompatibility, no artifact/recording-schema migration, no broad GUI
redesign, no push.

Acceptance criteria:

- OpenCV VideoCapture backend implements the live Camera source contract.
- Captures from a deterministic video-file source in automated tests.
- Captured frames record via CameraRecordingSession.
- Finalized recordings replay through the existing image-folder adapter.
- GUI exposes OpenCV Live Camera only when capability available, else
  disabled with clear explanation.
- Fake live Camera behavior unchanged.
- Timestamps honestly represented as host monotonic unless stronger evidence
  exists.
- No physical camera required for automated validation.
- Existing Camera, IMU, M7, M8b, M8c, M8d, M8e tests remain passing.
- Full desktop-dev and system-deps suites pass.
- No generated video/recording/screenshots/build outputs/imgui.ini/literal
  ./~/local settings committed (a tiny deterministic fixture is acceptable if
  intentionally added and justified).
- Clean working tree after commit.
- Commit title: feat: add opencv live camera backend
- Nothing pushed.

Special repository state:

Verify clean base wave/m8e-guided-gui-live-capture-integration at d9d69f9.
Preserve M7a-M8e history without rebase/squash/rewrite. Baseline: desktop-dev
121/121, system-deps 101/101. Generic smoke backend, not the final
Basler/PTP backend. Inspect any repo-local ./~ before removal; never
`rm -rf ~`.

Additional validation:

Focused tests: OpenCV live Camera backend, invalid source handling,
video-file source capture, EOF handling, M8c Camera recording replay, M8e
GUI live Camera integration, fake Camera backend regression, guided Camera
workflow regression, headless smoke behavior. Then
`ctest --test-dir build/desktop-dev --output-on-failure` and
`bash scripts/build_and_test.sh system-deps`. Repeat focused OpenCV backend
tests to detect lifecycle/thread flakes. Xvfb/frame capture of the Camera
Live source selector (unavailable/available), video-file capture
finalization, handoff, and 640px layout. Keep generated videos/recordings/
screenshots outside the repo unless a tiny deterministic fixture is
intentionally added and justified.

Documentation:

docs/manual_validation/runs/m8f_opencv_camera_backend.md (new),
docs/architecture/live_source_architecture.md,
docs/native_gui_workbench.md,
docs/demo/phase1_camera_imu_gui_operator_guide.md.

Commit title: feat: add opencv live camera backend
```
