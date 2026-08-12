# M8g Serial live IMU backend

Adds the first real live IMU backend: a POSIX serial (UART) reader that
speaks the existing canonical CSV grammar over a line-oriented byte stream,
selected after a repository/hardware transport audit (see
[`docs/agent_prompts/tasks/M8g_first_real_imu_backend.md`](../../agent_prompts/tasks/M8g_first_real_imu_backend.md)).
Validates the complete live IMU path (M8b contract -> M8d
`ImuRecordingSession` -> M8e GUI live capture controls -> finalized
`imu.csv` -> existing `imu_csv` loader -> raw preview) against a real serial
device or a deterministic CSV fixture file. This is **not** a vendor SDK
backend and does not implement UDP, device discovery, sample-rate
negotiation, or reconnect.

## Transport audit (performed before any implementation)

A repository-wide search found **zero** existing serial/UART code
(`termios`, `/dev/tty*` handling, `libserialport`, `boost::asio`) and
**zero** UDP/socket code (`sys/socket.h`, `asio`) anywhere in the tree. The
only concrete, working IMU protocol/format asset was the `imu_csv` adapter
(`adapters/imu_csv/`) — a plain-text CSV grammar (one header row with
recognized aliases, unit inference, canonical int64-ns conversion) that
parses `std::ifstream`, not a hardware transport.
`docs/architecture/live_source_architecture.md` section 9's roadmap table
names "Serial IMU (CSV/binary-over-serial)" and "UDP IMU (vendor UDP packet
streams)" as unbuilt future categories with no vendor commitment; ADR/design
docs mention vendor formats (XSens, VectorNav, ADIS, rosbag) only as
future-addable, never implemented. No ROS/ROS2 code exists in this
repository — only doc mentions of keeping ROS adapters out of core, and a
test asserting the `ros2` capability is absent. `vcpkg.json` has no serial
or networking library; POSIX `termios` and BSD sockets are both available
with zero new dependency either way. This host has no `/dev/ttyUSB*` or
`/dev/ttyACM*` devices, no `pyserial`, and no USB-serial or IMU hardware on
`lsusb` — confirmed and reported honestly rather than assumed.

**Decision**: a Serial (UART) backend that reuses the *existing* CSV row
grammar as its wire format — one header row (same aliases `imu_csv`
recognizes: `t`/`timestamp`/`time`/`time_s`/`timestamp_ns`, `wx`/`gyro_x`
..`az`/`accel_z`), then one newline-terminated CSV row per sample — rather
than inventing a new binary protocol with zero repository evidence. This
satisfies the task contract's decision order: it reuses the one native
packet/parser contract that already exists (the CSV grammar) instead of
guessing a wire format; it is a direct serial backend, not a vendor SDK;
exactly one transport; no ROS2 dependency. It does not trigger the
"insufficient evidence" stop condition because the packet shape is not
ambiguous: the architecture doc explicitly names "Serial IMU
(CSV/binary-over-serial)" as the intended next category, and the CSV
grammar itself is fully specified by the existing adapter. `adapters/imu_csv`
itself is unmodified; the new backend implements its own equivalent line
parser to keep the change scoped to one backend module.

## Implemented behavior

- **Capability and build flag**: `kLiveImuSerial` (`"live_imu_serial"`) in
  `capability_registry.hpp`, enabled under a new
  `MSCAL_WITH_SERIAL_IMU_BACKEND` CMake option (`cmake/Capabilities.cmake`,
  default **ON**), independent of `MSCAL_WITH_GUI` so headless unit tests
  exercise the backend even without a GUI build. `sources/live_serial_imu/`
  is only `add_subdirectory()`-ed when the flag is on; the GUI links it
  conditionally (`if(MSCAL_WITH_SERIAL_IMU_BACKEND AND TARGET
  mscal_sources_live_serial_imu)`). The `no-aprilgrid` preset now also sets
  the flag `OFF`, proving the capability-off build/link path stays clean
  (103/103 -> unaffected by this wave's own change, then confirmed clean
  again after this wave's addition; see Validation record), the same way it
  already proves this for AprilGrid and the OpenCV Camera backend. No new
  vcpkg dependency: POSIX `termios`/`unistd` are already available wherever
  this repo builds.
- **`SerialLiveImuSource`** (`sources/live_serial_imu/`) implements the M8b
  `ILiveImuSource` contract with a PIMPL'd `termios`/POSIX-fd
  implementation (no POSIX-specific types in the public header, matching
  `backends/opencv_intrinsics` and `sources/live_opencv`). Device selector
  convention (`LiveImuSourceConfig::device`): `"<path>[@<baud>]"` — after
  `stat()`, a character device (`S_ISCHR`) opens a real serial port in raw
  8N1 mode at the given baud (default 115200; 9600-921600 supported) with
  `VMIN=0, VTIME=5` (a bounded 0.5 s per-read timeout); a regular file
  (`S_ISREG`) is read as a deterministic newline-delimited CSV fixture, the
  hardware-free path automated tests use, mirroring `live_opencv`'s
  `CAP_IMAGES` image-sequence fixture. Any other path type (or a `stat()`
  failure) is a structured, non-crashing open failure.
- **Wire grammar**: identical column set to `adapters/imu_csv` — one header
  row (same alias set), then one CSV row per line. A malformed row is a
  counted, skipped `recording_rejected_invalid` — never fatal, since a live
  byte stream can carry transient noise; a malformed *header* (missing
  required columns) is a structured `Error` state, matching the CSV
  adapter's fail-fast behavior on a bad header. Timestamp unit: an explicit
  header hint (`timestamp_ns` -> ns, `time_s` -> s) wins; otherwise the
  *first* successfully parsed row's magnitude decides the unit for the
  whole capture run (cached, not re-inferred per line) — a streaming
  approximation of `imu_csv`'s whole-file median heuristic, documented as
  such in the backend header.
- **Timestamps**: the parsed line timestamp (when present) is treated as
  `t_device_ns` with `device_clock_domain = DeviceEpochUnknown` — the
  firmware clock's epoch and quality are not knowable from this backend
  alone. Host `CLOCK_MONOTONIC`/`steady_clock` receive time is always also
  recorded. Selection follows the shared M8b `LiveTimestampSelector`
  (device > host precedence, repair, anomaly counters) unchanged.
  `has_device_timestamps` is honestly reported `true` because the wire
  grammar *structurally* carries a timestamp column — not because any real
  firmware was validated against it (no hardware was available for this
  wave; see "Manual hardware validation" below).
- **Threading and shutdown**: a dedicated acquisition thread owns the
  (bounded) `read()` call. For the real-serial path, `VTIME=5` (0.5 s)
  bounds every read attempt, so `stop()` is checked frequently and
  completes promptly even on an idle line — a *tighter* bound than M8f's
  OpenCV Camera backend achieves (bounded by one frame period, which for a
  free-running low-rate device could exceed 0.5 s), though still not the
  full provisional M8a 5 s stop-timeout policy value, and unvalidated
  against real hardware. A negative `read()` with `EAGAIN`/`EWOULDBLOCK`/
  `EINTR` is a benign timeout (continues the loop, honestly distinguished
  from a device failure); any other negative `read()` (e.g. `EIO`, `ENXIO`)
  transitions `Capturing -> Error`, matching architecture doc section 3 —
  something M8f's OpenCV backend could not do since `cv::VideoCapture`
  can't distinguish a real failure from EOF. For the fixture-file path, a
  zero-byte read is a genuine EOF: production ends but, mirroring
  `FakeLiveImuSource`/`OpenCvLiveCameraSource`'s finite-script completion,
  lifecycle state stays `Capturing` until the caller calls `stop()`, which
  then finalizes a **complete** recording.
- **GUI integration** (`gui/workbench/imu_serial_live_capture.{hpp,cpp}`,
  sibling of the M8e `imu_live_capture.{hpp,cpp}` fake panel and the M8f
  `camera_opencv_live_capture.{hpp,cpp}` real-backend precedent): the IMU
  source-type combo gained a third entry, "Serial Live IMU" (index 2),
  alongside "CSV file" / "Live IMU (fake)". Selecting it and
  `imu_serial_live_capture_available()` being false shows the existing
  disabled+tooltip pattern; when available, a free-text device field (path,
  optionally `@baud`) plus the same Configure/Open/Start Recording/Stop
  Recording/Reset lifecycle controls and monitoring counters as the fake
  panel, plus explicit capability-limitation text (device timestamps when
  the wire grammar's column is present, else host; no sample-rate
  negotiation; no reconnect). Finalization handoff into the existing CSV
  guided workflow reuses the exact same code path
  `imu_raw_preview.cpp` already uses for the fake
  (`preload_imu_data_source(...)`). The M8e fake panel,
  `imu_live_capture.{hpp,cpp}`, is untouched.
  `imu_serial_live_capture.cpp` always compiles into the GUI target (like
  `native_file_dialog.cpp` and `camera_opencv_live_capture.cpp`); its
  top-level `#if MSCAL_WITH_SERIAL_IMU_BACKEND` guards the real
  implementation, with a safe stub (`available() == false`, every command a
  no-op) when the flag is off, so the GUI build never depends on the
  backend library existing.
- **Session persistence**: `GuidedImuWorkflowState` gained one additive
  optional-with-default field, `serial_live_imu_device` (default
  `"/dev/ttyACM0"`), following the exact `opencv_live_camera_device`
  pattern (`session_file_loader.cpp`/`session_file_writer.cpp`); legacy
  session files without the key still load unchanged.
- **Headless and Xvfb hooks**: `--smoke-exit-after-serial-imu-record
  --live-capture-output-dir <dir> --serial-imu-device <path-or-fixture>`
  (in-process capture + manifest check, no display, before any GLFW call,
  mirroring `--smoke-exit-after-opencv-camera-record` exactly);
  `--guided-imu-source-type serial_imu` + `--live-capture-autorun` drives
  the serial backend (using `--serial-imu-device`) through the same
  deterministic Configure->Open->Start->wait->Stop autorun sequence the
  fake uses. Existing headless smoke flags and behavior are unchanged.

## Tests added

- `unit_serial_live_imu_source` (`sources/live_serial_imu`, no GUI): backend
  lifecycle (Unconfigured->Configured->Ready->Capturing->Stopped->
  Configured), illegal-transition rejection, open failure on an invalid
  source (`Error` state + structured message), canonical device-timestamp/
  unit/monotonic-host-timestamp validation, malformed-row skip-and-count
  (not fatal), malformed-header structured `Error`, preview/recording
  independence under queue overflow, and the keystone replay: fixture-file
  capture -> `ImuRecordingSession` -> existing `imu_csv` adapter round trip.
  Runs in **both** `desktop-dev` and `system-deps` (not gated on
  `MSCAL_WITH_GUI`).
- `unit_imu_serial_live_capture` (GUI-linked): the panel controller in
  isolation via `imu_serial_live_capture_autorun`, using a deterministic
  CSV fixture written at test runtime (no new binary fixture); covers
  Finalized-complete with exact counters, idempotent stop,
  directory-collision refusal, reset, and invalid-source open failure
  (`source_state == "error"`).
- `e2e_native_gui_serial_imu_backend.py`: headless smoke (valid and invalid
  device), plus two Xvfb `--live-capture-autorun` render-frame passes
  (1280x800 and a 640px narrow layout) using the same fixture. Skips
  gracefully when the GUI binary isn't built or `xvfb-run` is unavailable.
- `test_session_file_writer.cpp` extended: round-trips
  `serial_live_imu_device` through save -> load, asserting both the emitted
  YAML key/value and the parsed value.
- A manual (uncommitted, not part of the automated suite) sanity check
  confirmed the real-serial `termios` code path is reachable and fails
  cleanly against a real POSIX character device: opening `/dev/null`
  (present on every Linux host) returns a structured `BackendUnavailable`
  error (`tcgetattr` fails with `ENOTTY` since `/dev/null` is not a tty) and
  a clean `Error` state, never a crash. This was not made an automated
  regression test since `/dev/null`'s exact `tcgetattr` error text is not a
  contract this backend should pin.

No detector, calibration-math, CLI, or recording-schema behavior was
touched; `unit_imu_live_capture`, `unit_camera_live_capture`,
`unit_camera_opencv_live_capture`, `unit_camera_guided_workflow`,
`unit_imu_guided_workflow`, `unit_live_imu_recording[_replay]`, and all M7
diagnostics tests pass unchanged. `adapters/imu_csv` is unmodified.

## Xvfb visual inspection (via the e2e script)

`e2e_native_gui_serial_imu_backend.py`'s Xvfb passes exercise
`--guided-imu-source-type serial_imu --serial-imu-device <fixture>
--live-capture-autorun --smoke-render-frames 3` at both 1280x800 and a
640px narrow layout; both passed with no ImGui crash markers in stdout/
stderr, confirming the panel reaches a Finalized handoff into the CSV
guided workflow at both window sizes without manual timing or interaction.
The "Serial Live IMU option disabled when the capability is absent" state
was not separately screenshotted (a throwaway
`-DMSCAL_WITH_SERIAL_IMU_BACKEND=OFF` configuration was not built for a
screenshot); the `no-aprilgrid` preset build below confirms the same
disabled-capability code path builds and links cleanly with the backend
library entirely absent, which is the higher-value check for a headless
capability-off proof (mirroring the M8f precedent's own reasoning for why a
second GUI binary variant is disproportionate for one assertion).

## Manual hardware validation

No physical IMU is attached to this host — no `/dev/ttyUSB*`/`/dev/ttyACM*`
device exists, `pyserial` is not installed, and no USB-serial bridge
(CP210x/FTDI/CH340) appears in `lsusb`. This was established during the
repository/hardware audit before any code was written (see "Transport
audit" above) and reconfirmed at the end of this wave; no manual real-device
smoke test was performed. All real-serial code paths (`termios`
configuration, `S_ISCHR` detection, baud-rate mapping, `VMIN=0`/`VTIME=5`
bounded reads, `EIO`/`ENXIO` -> `Error` transition) are implemented but
exercised only structurally: a standalone manual check against `/dev/null`
(a real character device, but not a tty) confirmed the `S_ISCHR` branch is
reachable and fails cleanly (see "Tests added" above); the fixture-file
(`S_ISREG`) path is exercised thoroughly by the automated suite. If a real
serial IMU becomes available, the manual smoke test is: `mscal-gui` ->
IMU Calibration -> Serial Live IMU -> device `/dev/ttyACM0` (or the correct
port, at the firmware's baud rate) -> Configure -> Open -> Start Recording
-> observe the live preview gyro/accel values and counters advancing in
real time -> Stop Recording -> confirm the finalized recording hands off
into the CSV guided workflow with real captured samples -> confirm no GUI
freeze during Open/Start -> confirm the recording directory is under
`/tmp/mscal/<session>/imu/recording`, outside the repository -> optionally,
if enough stationary data was captured, confirm `imu-calibrate` accepts the
resulting `imu.csv` (not required to produce a meaningful Allan result from
a short smoke recording).

## Relationship to a future vendor-SDK or UDP IMU backend

This wave's boundary from the architecture doc's M8g roadmap entry: the
serial backend is the audited "Serial IMU (CSV/binary-over-serial)"
category from section 9's future-categories table, explicitly separate from
a UDP vendor-packet backend or an IMU vendor SDK. `kLiveImuSerial` is its
own capability string, independent from any future `live_imu_backend`- or
vendor-specific capability, so a later UDP or vendor-SDK wave adds a new
capability and a new GUI combo entry without touching this backend or its
tests. No UDP, vendor-SDK, or ROS2 code exists anywhere in this build.

## Validation record

Observed on 2026-08-12:

- `bash scripts/check_env.sh`: 14 OK, 0 WARN, 0 FAIL.
- `cmake --build build/desktop-dev`: clean, no new warnings from any file
  added or modified in this wave.
- Focused: `unit_serial_live_imu_source`, `unit_imu_serial_live_capture`,
  `e2e_native_gui_serial_imu_backend` all pass; `unit_imu_live_capture`,
  `unit_camera_live_capture`, `unit_camera_opencv_live_capture`,
  `unit_camera_guided_workflow`, `unit_imu_guided_workflow`,
  `unit_live_imu_recording[_replay]`, `unit_session_file_writer`
  (extended), and the headless `--smoke-exit-after-*` flags all pass
  unchanged.
- `ctest --test-dir build/desktop-dev`: **127/127** passed (124 M8f
  baseline + 3 new: `unit_serial_live_imu_source`,
  `unit_imu_serial_live_capture`, `e2e_native_gui_serial_imu_backend`).
- `bash scripts/build_and_test.sh system-deps`: **105/105** passed (103
  M8f baseline + `unit_serial_live_imu_source` + gracefully-skipping
  `e2e_native_gui_serial_imu_backend`; `unit_imu_serial_live_capture` is
  GUI-linked and correctly absent since `MSCAL_WITH_GUI=OFF`).
- `cmake --preset no-aprilgrid && cmake --build build/no-aprilgrid` (the
  preset now also sets `MSCAL_WITH_SERIAL_IMU_BACKEND=OFF`, proving the
  capability-off build/link path stays clean, the same way this preset
  already proves it for AprilGrid and the OpenCV Camera backend):
  **103/103** passed; `ninja -t targets` confirmed no
  `mscal_sources_live_serial_imu` target was configured.
- Flake checks: 20x direct repeat of both new native unit tests
  (`unit_serial_live_imu_source`, `unit_imu_serial_live_capture`, 40 runs
  total): 0 failures.
- Manual Xvfb inspection: both `e2e_native_gui_serial_imu_backend.py`
  render-frame passes (1280x800, 640px narrow) reached a Finalized handoff
  with no ImGui crash markers — see "Xvfb visual inspection" above.
- Manual hardware validation: not performed (no physical serial IMU
  attached to this host); a standalone structural check against `/dev/null`
  confirmed the real-serial `termios` code path is reachable and fails
  cleanly — see "Manual hardware validation" above.

## Policy values still awaiting real hardware validation

- The 0.5 s (`VTIME=5`) per-read bound is implemented and structurally
  reachable, but has never been exercised against a real serial IMU
  stream; whether firmware timestamp values are monotonic/plausible enough
  for `has_device_timestamps = true` to be a good default in practice is
  unvalidated.
- Baud-rate mapping supports the common 9600-921600 set; an unlisted rate
  is a structured `InvalidArgument` failure, unvalidated against real
  hardware.
- Recording queue capacity (16384 samples, matching the M8a/M8d IMU
  default) remains a provisional policy default, unchanged by this wave.

## M8h boundary

- M8h: live-source validation and release prep — end-to-end hardware
  calibrations (once Camera and/or IMU hardware becomes available), docs,
  operator guide, defaults tuning. No UDP or vendor-SDK IMU backend, no
  device discovery, no PTP/Camera-IMU synchronization, no provisional
  calibration, no online Allan calculation, or broad GUI redesign happened
  in M8g.
