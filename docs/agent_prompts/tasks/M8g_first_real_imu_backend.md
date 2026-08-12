```text
Wave: M8g
Title: First real IMU backend
Type: Hardware transport audit and first production live IMU backend

Base branch: wave/m8f-opencv-camera-backend
Base commit: b730123
Create branch: wave/m8g-first-real-imu-backend

Objective:

Add the first real IMU backend to the M8 live-source architecture, mirroring
the M8f OpenCV Camera backend precedent: satisfy the M8b ILiveImuSource
contract, integrate with the M8d ImuRecordingSession unchanged, and feed the
M8e Guided Live IMU workflow, with an audited transport choice rather than an
invented one.

Audit findings (performed before any implementation):

- Repo-wide search found zero serial/UART code (no termios, no /dev/tty*
  handling, no libserialport, no boost::asio) and zero UDP/socket code
  (no sys/socket.h, no asio) anywhere in the tree.
- The only real IMU protocol/format asset is the `imu_csv` adapter
  (adapters/imu_csv/): a plain-text CSV grammar — one header row with
  recognized aliases (t/timestamp/time/time_s/timestamp_ns,
  wx|gyro_x..wz|gyro_z, ax|accel_x..az|accel_z), unit inference from the
  header or value magnitude, canonical int64-ns conversion. This is a
  file-format parser, not a hardware transport.
- docs/architecture/live_source_architecture.md section 9's roadmap table
  names "Serial IMU (CSV/binary-over-serial)" and "UDP IMU (vendor UDP
  packet streams)" as unbuilt future categories with no vendor commitment.
  ADR/design docs mention vendor formats (XSens, VectorNav, ADIS,
  rosbag) only as future-addable, never implemented.
- No ROS/ROS2 code exists (only doc mentions of keeping ROS adapters out of
  core, and a test asserting ros2 capability is absent).
- vcpkg.json has no serial or networking library; POSIX termios and BSD
  sockets are both available with zero new dependency either way.
- This host has no /dev/ttyUSB*/ttyACM* devices, no pyserial, and no
  USB-serial or IMU hardware on lsusb — confirmed, expected, and reported
  honestly rather than assumed.
- sources/live_opencv/ (M8f) is the structural precedent: PIMPL public
  header, a dedicated MSCAL_WITH_* CMake option requiring no new vcpkg
  dependency (OpenCV was already mandatory), a capability string
  independent of MSCAL_WITH_GUI, a device-selector convention that doubles
  as the deterministic hardware-free test path, and a sibling GUI panel
  file next to the existing fake panel.

Transport decision: a Serial (UART) live IMU backend,
`SerialLiveImuSource` in `sources/live_serial_imu/`, that speaks the
existing canonical CSV grammar over a line-oriented serial byte stream
(newline-delimited ASCII rows using the same header aliases and column
order `imu_csv` already recognizes) rather than a new binary protocol.
This satisfies the decision order: (1) it reuses the one native
packet/parser contract that already exists — the CSV row grammar — instead
of inventing a new wire format; (2) it is a direct Serial/UART backend, not
a vendor SDK; (3) exactly one transport; (4) no ROS2 dependency; it does not
trigger the "insufficient evidence" stop condition because the packet shape
is not ambiguous — the architecture doc explicitly names "Serial IMU
(CSV/binary-over-serial)" and the CSV grammar itself is fully specified by
the existing adapter. POSIX termios needs no new vcpkg dependency, mirroring
how M8f reused an already-mandatory dependency instead of adding one.
Device selector convention (LiveImuSourceConfig::device): a path to a
POSIX character device (e.g. "/dev/ttyACM0", optionally suffixed
"@<baud>", default 115200) opens a real serial port in raw 8N1 mode with a
bounded per-read timeout; any other existing path is treated as a
deterministic newline-delimited CSV fixture file (mirroring OpenCV's
CAP_IMAGES image-sequence-as-camera-fixture precedent) — the hardware-free
path automated tests use. adapters/imu_csv itself is not modified; the new
backend implements its own equivalent line grammar to keep the change
scoped to one backend module, as required.

Required changes:

- sources/live_serial_imu/: SerialLiveImuSource implementing ILiveImuSource
  (PIMPL header, no termios types in the public header), real-serial and
  fixture-file acquisition paths, LiveTimestampSelector reuse for
  repair/anomaly accounting, honest capability report.
- New capability string kLiveImuSerial ("live_imu_serial") and CMake option
  MSCAL_WITH_SERIAL_IMU_BACKEND (default ON; POSIX-only, no new vcpkg
  dependency), following the kLiveCameraOpenCv/MSCAL_WITH_OPENCV_CAMERA_
  BACKEND pattern exactly.
- gui/workbench/imu_serial_live_capture.{hpp,cpp}: sibling panel of
  imu_live_capture.{hpp,cpp} (M8e fake) and camera_opencv_live_capture
  (M8f), same non-blocking Configure/Open/Start Recording/Stop
  Recording/Reset lifecycle against the unmodified ImuRecordingSession,
  safe stub when the capability is absent.
- IMU Guided source-type combo gains a third entry ("Serial Live IMU")
  alongside "CSV file" / "Live IMU (fake)"; GuidedImuWorkflowState gains one
  additive field for the configured device string; session persistence
  round-trips it with the existing default-when-absent pattern.
- Headless smoke flags mirroring M8e/M8f shape:
  --smoke-exit-after-serial-imu-record, --serial-imu-device,
  --guided-imu-source-type serial_imu wired into the existing
  --live-capture-autorun path.
- Unit tests: backend lifecycle/illegal-transition/invalid-source tests and
  the keystone replay (SerialLiveImuSource fixture-file capture ->
  ImuRecordingSession -> existing imu_csv adapter round trip), a GUI panel
  controller test, and an e2e headless-smoke script, mirroring the M8f test
  set. No test requires real hardware.
- If suitable hardware is present on this host, perform a bounded real
  IMU smoke test (real IMU -> backend -> GUI/backend capture ->
  ImuRecordingSession -> imu.csv -> existing loader -> raw preview); this
  audit found none attached, so this step is documented as not performed
  rather than fabricated.

Non-goals:

- No second real IMU transport (no UDP, no vendor SDK).
- No Camera backend changes.
- No PTP implementation.
- No Camera-IMU synchronization or extrinsic calibration.
- No online Allan calculation.
- No ROS2 runtime dependency.
- No calibration-math changes.
- No artifact or CLI incompatibility; adapters/imu_csv is not modified.
- No stereo or multi-camera work.
- No broad architecture rewrite.
- Do not push.

Acceptance criteria:

- The selected transport is justified by the audit above, recorded in this
  file and in the architecture doc.
- SerialLiveImuSource satisfies ILiveImuSource and records through the
  unmodified M8d ImuRecordingSession with no special replay path.
- The existing imu_csv loader and Guided IMU workflow consume the recorded
  imu.csv unchanged.
- Timestamp policy (device-when-present else host, ns) and unit semantics
  (rad/s, m/s^2) are explicit and documented.
- Fake-source and existing Camera/IMU workflows remain unchanged.
- Hardware-independent automated regression coverage exists (fixture-file
  transport; no real device required).
- Full desktop-dev and system-deps suites pass.
- Hardware validation is documented as not performed (no IMU hardware
  attached to this host), not claimed.
- Working tree is clean after commit.
- Commit title: feat: add first real live imu backend
- Nothing is pushed.

Special repository state: None.

Additional validation:

- ctest label live_source and the new serial_imu_backend-labeled tests, in
  addition to the full suites required by the canonical protocol.

Documentation:

- docs/manual_validation/runs/m8g_first_real_imu_backend.md — new file,
  mirroring the m8f validation-record structure, including the transport
  audit summary and an honest "no hardware attached" statement.
- docs/architecture/live_source_architecture.md — new "Implementation
  status — M8g" section (mirroring section 19) plus a roadmap-table update
  marking M8g Done with the selected transport and rationale.

Commit title: feat: add first real live imu backend
```
