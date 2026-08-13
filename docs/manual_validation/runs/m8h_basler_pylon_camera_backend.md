# M8h Basler pylon live Camera backend

Adds the industrial single-Camera live backend on the Basler pylon SDK, the
`live_camera_basler_pylon` capability §9 of the architecture reserves,
distinct from the M8f generic OpenCV smoke-test backend. It drives one Basler
device through the pylon `CInstantCamera` grab loop and feeds the unchanged
M8c `CameraRecordingSession` -> image_folder -> guided Camera calibration
path. Validation record for
[`../../agent_prompts/tasks/M8h_basler_pylon_camera_backend.md`](../../agent_prompts/tasks/M8h_basler_pylon_camera_backend.md).

## SDK / hardware audit (performed before implementation)

The Basler pylon Camera Software Suite is PROPRIETARY and installer-only (not
a vcpkg port, not an apt package). It was installed at `/opt/pylon`,
version **12.2.1.1300** (`PYLON_VERSION_MAJOR=12`), and every API used was
confirmed against the actually-installed headers rather than assumed:

- CMake package config `/opt/pylon/share/pylon/cmake/pylon-config.cmake`
  provides the imported target `pylon::pylon`; `find_package(pylon 12 CONFIG)`
  + link `pylon::pylon` is the supported integration.
- Confirmed from headers: `CTlFactory::GetInstance/EnumerateDevices/
  CreateDevice/CreateFirstDevice`; `CInstantCamera Open/Close/IsOpen/
  StartGrabbing(EGrabStrategy,EGrabLoop)/StopGrabbing/IsGrabbing/
  RetrieveResult(unsigned,CGrabResultPtr&,ETimeoutHandling)/GetDeviceInfo`;
  `CGrabResultData GrabSucceeded/GetErrorCode/GetErrorDescription/
  GetPixelType/GetWidth/GetHeight/GetBuffer/GetBufferSize/GetTimeStamp
  (uint64)/GetBlockID/GetNumberOfSkippedImages`; `CDeviceInfo GetModelName/
  GetSerialNumber/GetDeviceClass`; `PixelType.h` EPixelType symbols +
  `IsBayer*` helpers; `CImageFormatConverter`; the `CFloatParameter/
  CIntegerParameter/CEnumParameter/CBooleanParameter` GenApi wrappers.
- **Camera emulator transport** (`libpylon_TL_camemu.so`): with
  `PYLON_CAMEMU=<n>` the SDK enumerates n `BaslerCamEmu` devices (model
  "Emulation", serials `0815-000N`) that grab real frames through the same
  `CInstantCamera`/`RetrieveResult` path a physical device uses. A probe
  compiled against `pylon-config` and run here confirmed the full pipeline
  (enumerate -> open -> StartGrabbing(GrabLoop_ProvidedByUser) ->
  RetrieveResult -> GrabSucceeded -> Mono8 1024x1040 -> stop -> close). The
  emulator's `PixelFormat` node offers Mono8/BGR8Packed/RGB8Packed/BayerXX8
  and its `ExposureTime`/`Gain`/`AcquisitionFrameRate`/`Width`/`Height`
  nodes are settable, so pixel-format handling and camera controls get REAL
  (hardware-free) runtime coverage.
- The emulator returns `GetTimeStamp()==0` (no device timestamp) and exposes
  no `PtpStatus`/`GevIEEE1588Status` node, so the device-timestamp and PTP
  paths honestly report unavailable on it.
- **No physical Basler camera is attached** to this host (no Basler USB VID
  2676 on `lsusb`; no Basler GigE device on the visible NICs). Real-hardware
  validation was therefore NOT performed; the emulator provides real-SDK
  (not physical-device) validation. Genuine-device-timestamp, PTP, GigE
  transport, and real exposure/gain behavior are implemented defensively and
  documented here as hardware-unvalidated (the M8f/M8g precedent).

## Implemented behavior

- **Capability + build flag**: `kLiveCameraBaslerPylon`
  (`"live_camera_basler_pylon"`) under `MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND`
  (**default OFF** — pylon is an optional, proprietary, system-discovered
  dependency, unlike always-present OpenCV). `cmake/Modules/FindPylonSdk.cmake`
  discovers the SDK via its vendored config (honoring `$PYLON_ROOT`/
  `$PYLON_DEV_DIR`/`/opt/pylon`); `cmake/Capabilities.cmake` auto-disables the
  flag with a warning if the SDK is absent, so configure never hard-fails on
  a host without pylon. Independent of `MSCAL_WITH_GUI`. `sources/
  live_basler_pylon/` is only `add_subdirectory()`-ed when the flag survives
  discovery; the GUI links it conditionally.
- **`PylonLiveCameraSource`** (`sources/live_basler_pylon/`) implements the
  M8b `ILiveCameraSource` contract with a PIMPL'd `CInstantCamera` (no pylon
  types in the public header, matching `sources/live_opencv`). A dedicated
  acquisition thread calls `RetrieveResult(500 ms, TimeoutHandling_Return)`
  in a loop, so `stop()` (request shutdown, `StopGrabbing`, join) is prompt;
  no pylon exception escapes the thread (`GenericException` caught around
  open/grab). A grab exception (e.g. device disconnect) transitions
  `Capturing -> Error` with a sticky message; a single unsuccessful grab is
  counted (`recording_rejected_invalid`) and non-fatal. Frames carry a
  monotonic per-run seq and an immutable owned payload copied out of the grab
  buffer inside the acquisition thread.
- **Device selector** (`LiveCameraSourceConfig::device`): `""` -> first
  device; a decimal `N` -> the Nth enumerated device; `camemu://N` ->
  emulator index N; any other string -> match by serial number.
- **Pixel formats**: Mono8 -> Gray8, BGR8packed -> Bgr8, RGB8packed -> Rgb8
  (direct copy); Bayer{GR,RG,GB,BG}8 -> explicit `CImageFormatConverter` to
  BGR8packed -> Bgr8 (a documented conversion); anything else -> counted
  `recording_rejected_invalid`, never a silent reinterpretation. The
  requested format is set best-effort at open, trying both the SFNC spelling
  ("BGR8") and the older "*Packed" spelling via `TrySetValue(const char**)`.
- **Camera controls**: at open, best-effort `PixelFormat`/`Width`/`Height`/
  `AcquisitionFrameRate` (from the shared config) are applied via
  `TrySetValue` (missing/read-only nodes are skipped, never fatal); observed
  `ExposureTime` (reported in seconds), `Gain`, `AcquisitionFrameRate`, and
  node-presence capability flags are captured and surfaced in the GUI status
  (read-only). No generic GenICam node editor; interactive exposure/gain
  *setting* is intentionally not added (it would require extending the shared
  M8b config surface, a non-goal here) — the shared frame-rate config field
  is honored.
- **Timestamps**: host `CLOCK_MONOTONIC` receive time is always recorded and
  selected by default; the genuine pylon device timestamp
  (`GetTimeStamp()`) is preserved as `t_device_ns` ONLY when nonzero, with
  `device_clock_domain = DeviceEpochUnknown`. **No tick-frequency
  normalization to nanoseconds and no PTP-domain claim** are made in this
  wave (the emulator reports 0, so the tested/validated path is the host
  fallback; on real hardware the raw device value is passed through and is
  monotonic, which is sufficient for single-camera intrinsics per §5.3, but
  its nanosecond accuracy is unvalidated). PTP capability
  (`has_synchronized_timestamps`) is reported only if the device exposes a
  `PtpStatus`/`GevIEEE1588Status` node; **no PTP accuracy is claimed** and no
  Camera-IMU synchronization exists.
- **Loss accounting**: `GetNumberOfSkippedImages()` maps to
  `backend_dropped_before` / `LiveSourceStats.backend_reported_drops`.
- **GUI** (`gui/workbench/camera_basler_pylon_live_capture.{hpp,cpp}`, a
  sibling of the M8f OpenCV panel — the fake and OpenCV panels are
  untouched): the Camera source combo gained a 5th entry "Basler/pylon Live
  Camera"; disabled+tooltip when `kLiveCameraBaslerPylon` is absent;
  otherwise a device field plus the same Configure/Open/Start Recording/Stop
  Recording/Reset lifecycle and monitoring, showing model/serial/connection/
  size/format/exposure/gain/FPS/timestamp-source/PTP-status/frame+drop
  counters. Finalization handoff reuses the exact
  `scan_camera_dataset("sidecar_csv", ...)` path the OpenCV panel uses. The
  `.cpp` always compiles (top-level `#if MSCAL_WITH_BASLER_PYLON_CAMERA_
  BACKEND` guards the real impl, safe stub otherwise), so the GUI never
  depends on the backend library existing.
- **Session persistence**: `GuidedCameraWorkflowState` gained one additive
  field `basler_live_camera_device` (default `"0"`), round-tripped in
  `session_file_{loader,writer}` with the default-when-absent pattern; legacy
  sessions load unchanged.
- **Headless/Xvfb hooks**: `--smoke-exit-after-basler-camera-record
  --live-capture-output-dir <dir> --basler-camera-device <selector>`;
  `--guided-camera-source-type live_camera_basler_pylon` +
  `--live-capture-autorun` drive the Basler backend through a bounded
  configure/open/start/grab-N/stop cycle (a free-running camera has no EOF,
  so the autorun grabs a fixed frame count then stops). Mirrors the M8f
  shapes exactly.

### A static-destruction crash found and fixed

The first Xvfb autorun segfaulted at process exit inside pylon's logging
(`log4cpp_GenICam::Category::logva`) when the GUI panel's function-local
`static` singleton destroyed the pylon source during library teardown —
i.e. calling pylon `Close`/`DestroyDevice` (which log internally) after
pylon's own logging statics were gone. Fixed by tearing the Basler source
down explicitly at the end of `main()` (a `camera_basler_pylon_live_capture_
reset()` call, a safe no-op/stub when the backend is absent or was never
configured) while the pylon libraries are still fully initialized. After the
fix both Xvfb autorun passes (1280x800 and 640px) reach a Finalized handoff
with no crash.

## Tests added (none require physical Basler hardware)

- `unit_pylon_live_camera_source` (`sources/live_basler_pylon`, no GUI, run
  against `PYLON_CAMEMU`): lifecycle (Unconfigured->Configured->Ready->
  Capturing->Stopped->Configured), illegal-transition rejection, open
  failure on an invalid device index (`Error` state + message),
  pixel-format+timestamp mapping (Mono8 -> Gray8, host-selected timestamps
  since the emulator has none), BGR8 request -> Bgr8 frames (3 bytes/pixel),
  preview/recording independence under queue overflow, and the keystone
  replay (pylon grab -> `CameraRecordingSession` -> existing image_folder
  adapter). Runs in **both** `desktop-dev` and `system-deps`.
- `unit_camera_basler_pylon_live_capture` (GUI-linked, `PYLON_CAMEMU`): the
  panel controller via `camera_basler_pylon_live_capture_autorun` — Finalized
  handoff, idempotent stop, directory-collision refusal, reset, invalid-source
  open failure, and honest "no PTP / host timestamps" reporting.
- `e2e_native_gui_basler_pylon_camera_backend.py`: headless smoke (valid +
  invalid device) and two Xvfb `--live-capture-autorun` render-frame passes
  (1280x800 and 640px). Skips gracefully when the backend is not compiled in,
  or `xvfb-run`/pylon is unavailable.
- `test_session_file_writer.cpp` extended: round-trips
  `basler_live_camera_device` through save -> load.
- The `no-aprilgrid` preset sets `MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND=OFF`,
  proving the capability-off build/link path stays clean (no backend target
  configured).

No detector, calibration-math, CLI, or recording-schema behavior was
touched; the fake and OpenCV Camera backends, the serial IMU backend, and
all guided/recording/M7 tests pass unchanged.

## Validation record

Observed on 2026-08-13:

- `bash scripts/check_env.sh`: 14 OK, 0 WARN, 0 FAIL.
- `cmake --build build/desktop-dev` (pylon backend ON): clean; no new
  warnings from any file added or modified in this wave.
- Focused: `unit_pylon_live_camera_source`,
  `unit_camera_basler_pylon_live_capture`,
  `e2e_native_gui_basler_pylon_camera_backend` all pass; the M8b-M8g fake/
  OpenCV/serial live-source tests, guided Camera/IMU, recording, and session
  tests pass unchanged.
- `ctest --test-dir build/desktop-dev`: **130/130** passed (127 M8g baseline
  + 3 new).
- `bash scripts/build_and_test.sh system-deps` (pylon ON, GUI off):
  **107/107** passed (105 M8g baseline + `unit_pylon_live_camera_source` +
  gracefully-skipping e2e; the GUI panel test is correctly absent).
- `cmake --preset no-aprilgrid` (backend flag OFF) build + ctest:
  **104/104** passed; `ninja -t targets` confirmed no
  `mscal_sources_live_basler_pylon` target was configured.
- Auto-disable path exercised honestly: configuring with
  `-DMSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND=ON
  -DCMAKE_DISABLE_FIND_PACKAGE_pylon=ON` (SDK forced "not found") emitted the
  warning, forced the cache flag OFF, generated the `...=0` macro, and still
  wrote build files — proving graceful degradation on a pylon-less host.
- `ldd build/desktop-dev/apps/mscal_gui/mscal-gui` resolves the pylon shared
  libraries via rpath; `mscal-gui --smoke-exit` runs with no pylon
  environment, confirming the pylon-linked GUI does not regress non-Basler
  runs.
- Flake check: `unit_pylon_live_camera_source` +
  `unit_camera_basler_pylon_live_capture` via `ctest --repeat until-fail:10`:
  0 failures.
- Manual hardware validation: **not performed** — no physical Basler camera
  is attached to this host. See below.

## Manual hardware validation (not performed)

No Basler camera is attached (no Basler USB device, no evident Basler GigE
camera). All validation above uses pylon's camera emulator, which exercises
the real SDK grab pipeline but not a physical sensor, GigE/USB transport,
genuine device timestamps, PTP, or real exposure/gain optics. If a physical
Basler camera (the target is a GigE model) becomes available, the bounded
smoke test is: `mscal-gui` -> Camera Calibration -> Basler/pylon Live Camera
-> device blank/serial -> Configure -> Open -> observe model/serial/size/
format/exposure/gain/FPS and (if provided) device timestamp + PTP status ->
Start Recording -> watch preview + counters advance -> Stop Recording ->
confirm the finalized recording hands off into Image Folder with real frames
-> confirm no GUI freeze -> confirm the recording is under
`/tmp/mscal/<session>/camera/recording`, outside the repository. Record the
observed model/serial, resolution, pixel format, requested+observed frame
rate, exposure/gain, device-timestamp availability, PTP capability/status,
frame count, recording count, queue/drop counters, and clean stop/
finalization.

## Policy values still awaiting real hardware validation

- The device-timestamp passthrough (`GetTimeStamp()` -> `t_device_ns`,
  `DeviceEpochUnknown`) is unexercised (emulator reports 0). Tick-frequency
  normalization to nanoseconds and PTP-domain classification are explicitly
  deferred to a hardware-validation wave.
- PTP capability/status detection is code-present but untested (emulator has
  no PTP node).
- The 500 ms `RetrieveResult` timeout bounding `stop()` is validated only
  against the emulator; the provisional M8a 5 s stop timeout remains
  unimplemented.
- Best-effort exposure/gain/frame-rate/resolution node setting is validated
  against the emulator's node set only; real-device node availability and
  ranges are unvalidated.

## M8i / next boundary

- Live-source hardware-validation + release prep (once Camera and/or IMU
  hardware is available): real end-to-end calibrations, device-timestamp/PTP
  timing validation, defaults tuning. No multi-camera/stereo, Camera-IMU
  sync/extrinsics, PTP accuracy validation, online calibration, IMU backend
  change, or GenICam configuration UI happened in M8h.
