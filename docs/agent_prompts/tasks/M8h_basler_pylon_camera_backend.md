```text
Wave: M8h
Title: Basler pylon production live Camera backend
Type: Production Camera backend, capability integration, recording handoff, and hardware-ready validation

Base branch: wave/m8g-first-real-imu-backend
Base commit: 0d98b00
Create branch: wave/m8h-basler-pylon-camera-backend

Objective:

Add a production-oriented single-Camera Basler backend using the pylon SDK,
reusing the existing M8 live-source architecture end to end:

  Basler/pylon
  -> ILiveCameraSource (M8b contract)
  -> CameraRecordingSession (M8c)
  -> Guided Live Camera GUI (M8e/M8f seam)
  -> finalized image-folder dataset
  -> existing Camera calibration workflow

with NO duplication of the recording, calibration, detector, or GUI
lifecycle architecture already implemented in M8b-M8f.

Audit result (performed 2026-08-13 against the actually installed SDK):

The Basler pylon Camera Software Suite is installed at /opt/pylon,
version 12.2.1.1300 (PYLON_VERSION_MAJOR=12, MINOR=2, SUBMINOR=1). Evidence
inspected on THIS host (not assumed):

- CMake package config present: /opt/pylon/share/pylon/cmake/
  pylon-config.cmake defines imported target `pylon::pylon` (aggregating
  pylon::PylonBase, pylon::PylonUtility, pylon::Headers, GenICam::*).
  `find_package(pylon 12 REQUIRED CONFIG)` + link `pylon::pylon` is the
  supported integration; `pylon-config --cflags --libs` corroborates
  (-I/opt/pylon/include, -L/opt/pylon/lib -lpylonbase -lpylonutility -lGenApi
  -lGCBase).
- C++ API confirmed from the actual headers: CTlFactory::GetInstance(),
  EnumerateDevices(DeviceInfoList_t&), CreateDevice(CDeviceInfo)/
  CreateFirstDevice(); CInstantCamera Open/Close/IsOpen/StartGrabbing(
  EGrabStrategy, EGrabLoop)/StopGrabbing/IsGrabbing/RetrieveResult(
  unsigned timeoutMs, CGrabResultPtr&, ETimeoutHandling)/GetDeviceInfo();
  CGrabResultData GrabSucceeded/GetErrorCode/GetErrorDescription/
  GetPixelType/GetWidth/GetHeight/GetBuffer/GetBufferSize/GetTimeStamp
  (uint64)/GetBlockID/GetNumberOfSkippedImages; CDeviceInfo GetModelName/
  GetSerialNumber/GetDeviceClass/GetFullName; PixelType.h EPixelType
  (PixelType_Mono8, PixelType_BGR8packed, PixelType_RGB8packed, BayerXX8,
  ...) + IsBayer*/BitPerPixel/SamplesPerPixel helpers; CImageFormatConverter
  (ImageFormatConverter.h); CFloatParameter/CIntegerParameter/CEnumParameter
  wrappers for GenApi nodes.
- The SDK ships the camera-emulator transport (libpylon_TL_camemu.so). With
  PYLON_CAMEMU=<n> it enumerates n `BaslerCamEmu` devices (model
  "Emulation", serials 0815-000N). A probe compiled against pylon-config and
  run here confirmed the full pipeline: enumerate -> CreateDevice -> Open ->
  StartGrabbing(GrabLoop_ProvidedByUser) -> RetrieveResult -> GrabSucceeded
  -> Mono8 1024x1040 buffers -> StopGrabbing -> Close. The emulator's
  PixelFormat node offers Mono8/BGR8Packed/RGB8Packed/BayerXX8 and its
  ExposureTime/Gain/AcquisitionFrameRate/Width/Height nodes are settable, so
  pixel-format handling, explicit Bayer->BGR conversion, and camera controls
  all get REAL (hardware-free) runtime coverage via the emulator.
- The emulator returns GetTimeStamp()==0 and GetBlockID()==UINT64_MAX (no
  device timestamp, no block id), and exposes NO PtpStatus/GevIEEE1588Status
  node, so device-timestamp and PTP paths are honestly reported unavailable
  on it.
- No physical Basler camera is attached (no Basler USB VID 2676 on lsusb; no
  Basler GigE device on the visible NICs). Real-hardware validation
  therefore cannot be performed and is documented as not performed; the
  emulator provides real-SDK (not physical-device) validation.

Because every API call used is confirmed against the installed headers and
the core path is executed against the emulator, the backend is implemented
with NO invented behavior. Genuine-device-timestamp, PTP, and
transport-loss paths that the emulator cannot exercise are implemented
defensively and documented as hardware-unvalidated (matching the M8f/M8g
precedent).

Required changes:

- sources/live_basler_pylon/: PylonLiveCameraSource implementing the M8b
  ILiveCameraSource contract, single-camera only, PIMPL header with no pylon
  types leaking (matching sources/live_opencv). Reuses the shared M8b seams
  (BoundedDeliveryQueue, LatestValueSlot preview+advisory, LiveTimestamp-
  Selector, LiveSourceState, LiveSourceStats, LiveSourceInfo,
  LiveCameraFrame) and the M8c CameraRecordingSession + M8e/M8f GUI handoff
  unchanged. Dedicated acquisition thread calls RetrieveResult with a short
  bounded timeout so stop() is prompt; genuine Capturing->Error on a failed
  grab / disconnect; monotonic per-run seq; immutable owned payload copied
  out of the grab buffer inside the acquisition thread.
- Capability kLiveCameraBaslerPylon ("live_camera_basler_pylon") + compile
  flag MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND (default OFF; pylon is a
  system-discovered optional dependency, unlike always-present OpenCV),
  registered like kLiveCameraOpenCv/MSCAL_WITH_OPENCV_CAMERA_BACKEND (M8f)
  and kLiveImuSerial/MSCAL_WITH_SERIAL_IMU_BACKEND (M8g). Independent of
  MSCAL_WITH_GUI. cmake/FindPylonSdk.cmake (thin wrapper preferring the
  vendor pylon-config.cmake) discovers the SDK; the option auto-disables
  with a warning if the SDK is not found, so configure never hard-fails.
- Device selector (LiveCameraSourceConfig::device): "" -> first enumerated
  device; all-digits -> index into the enumerated list; otherwise -> match
  by serial number. "camemu://N" and PYLON_CAMEMU are the deterministic,
  hardware-free test path.
- Pixel formats: Mono8->Gray8, BGR8packed->Bgr8, RGB8packed->Rgb8 (direct
  copy); Bayer{GR,RG,GB,BG}8 -> explicit CImageFormatConverter to
  BGR8packed -> Bgr8 (documented conversion); anything else -> counted
  recording_rejected_invalid, never a silent reinterpretation.
- Camera controls (calibration-useful only, best-effort, defensive): exposure
  time, gain, acquisition frame rate, width/height. Missing nodes are
  caught and reported as capability-false; NO generic GenICam node editor.
- Timestamps: host CLOCK_MONOTONIC always; genuine device timestamp from
  GetTimeStamp() used only when nonzero, with device_clock_domain =
  DeviceEpochUnknown (no tick-frequency normalization or PTP-domain claim in
  this wave). PTP capability/status detected only if the device exposes the
  node; no synchronization-accuracy claim; no Camera-IMU sync.
- Backend/transport loss via GetNumberOfSkippedImages() mapped to
  LiveSourceStats.backend_reported_drops when available.
- GUI: camera source-type combo gains a 5th entry "Basler/pylon Live
  Camera"; disabled+tooltip when the capability is absent; when present,
  reuses the M8f Configure/Open/Start/Stop/Reset controls and the exact
  scan_camera_dataset("sidecar_csv", ...) handoff via a new sibling panel
  gui/workbench/camera_basler_pylon_live_capture.{hpp,cpp} (fake and OpenCV
  panels untouched). Shows model/serial/connection/size/format/exposure/
  gain/FPS/timestamp-source/PTP-status/frame+drop counters. Additive
  GuidedCameraWorkflowState field basler_live_camera_device round-tripped in
  session_file_{loader,writer}. Headless/Xvfb hooks
  --smoke-exit-after-basler-camera-record --basler-camera-device and
  --guided-camera-source-type live_camera_basler_pylon +
  --live-capture-autorun mirror M8f.

Non-goals:

- No multi-camera/stereo. No Camera-IMU sync or extrinsics. No PTP accuracy
  validation. No online/provisional calibration. No live target-detection/
  advisory. No IMU backend changes. No calibration/detector math changes. No
  breaking CLI/artifact/session/recording schema changes. No generic GenICam
  configuration UI. No push.

Acceptance criteria:

- Basler backend cleanly implements the existing single-Camera live contract
  and records through the unmodified M8c CameraRecordingSession into an
  image-folder dataset the existing adapter loads (no special Basler
  pipeline).
- pylon remains an optional (default-OFF, system-discovered) dependency;
  builds WITHOUT pylon remain valid and all existing suites pass.
- Timestamp/device/PTP claims are strictly evidence-based.
- Fake and OpenCV Camera backends remain working; Guided Camera regression
  passes.
- Full required suites pass; capability-off build proven.
- Working tree clean after commit.

Special repository state: None.

Additional validation: ctest label live_source and the new
basler_pylon_camera_backend-labeled tests; capability-off build
(no-aprilgrid preset, which forces the backend flags OFF); emulator-backed
unit + e2e coverage (PYLON_CAMEMU); real-hardware smoke documented as not
performed (no device attached).

Documentation:

- docs/manual_validation/runs/m8h_basler_pylon_camera_backend.md (new).
- docs/architecture/live_source_architecture.md (new "Implementation status
  — M8h" section + roadmap-table update).
- docs/native_gui_workbench.md and the operator guide (Basler source entry +
  capability-gating + emulator note).

Commit title: feat: add basler pylon live camera backend
```
