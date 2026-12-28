# ADR-0007: Data acquisition and native SDK integration

**Status:** Accepted (owner, 2026-10-28): a unified device layer that separates acquisition from the
algorithms and the GUI, so the same workflows run on recorded datasets, ROS 2 recordings and later live
sensors; offline interfaces and mock devices first; Basler first among the native drivers, through its
native SDK. **No hardware is connected to, configured or operated until the owner authorises it.**
Timing is not assumed (no hardware trigger, GNSS time or PTP assumed): `docs/timing.md`.
Implemented so far: section 1, the offline part of 2 and 3 (`src/devices`, `docs/devices.md`), the Basler
adapter behind `MSCAL_WITH_PYLON` (compiled, never run against hardware), section 6.
**Date:** 2026-10-23
**Deciders:** Product/project owner (layer, gates, SDK choice, when hardware is enabled), engineering
(details)

## Context

- The first rig: Jetson Orin NX 16 GB (JetPack 6.2, L4T R36.4.3, Ubuntu 22.04, aarch64), Basler camera,
  Aceinna OpenRTK330 IMU/GNSS; LiDAR later (product plan). The device runs ROS 2 Humble with vendor
  driver packages (pylon ROS 2 wrapper for the Basler, an OpenRTK330 driver) and records rosbag2 bags with
  `/basler/image_raw`, `/openrtk330/imu/data_raw`, `/openrtk330/gnss/fix` (device snapshot 2026-10-20,
  kept outside the repository).
- mscal today works on recorded data only: datasets referenced in place (EuRoC ASL, image folders, KITTI
  raw, TUM-VI `.npy`, IMU CSV), ROS 1 bags converted offline (`scripts/convert`). The capture window
  (ADR-0006, approved by the owner on 2026-10-23) replays a dataset; its frame source was planned as an
  interface so live sources can be added without changing the window.
- Owner direction (2026-10-23): move towards real device data and existing calibrations; plan the data
  acquisition interfaces and the native SDK integration architecture; **no hardware operation and no
  sensor settings change until explicitly authorised**; prefer the native SDK for live cameras; each
  sensor type gets its own capture controls, visualisations and quality indicators, sharing the capture
  window's principles.
- Rules: runs reproducible from recorded inputs; GUI and CLI call the same engine; no GUI framework below
  `apps/gui`; third-party types out of `model`, `store`, `engine` public headers.

## Decision

### 1. Everything is calibrated from a recording

Live capture writes an ordinary dataset (ASL layout: `mav0/<stream>/data.csv` + files) plus a
`capture.json` manifest, then imports it like any other dataset. Runs never read a live device; they
read the recording, so they stay reproducible and the same tasks, validators and viewers apply.

The manifest records, per stream: device identity (vendor, model, serial, firmware), the transport, a
**read-only snapshot of the device settings** at capture time (exposure, gain, trigger mode, rates,
IMU ranges), the clock domain of each timestamp, and the capture software version.

### 2. A `devices` layer

```
core -> model -> store -> data/targets -> devices -> algorithms -> engine -> apps
```

`devices` holds plain-type interfaces (no SDK types in public headers):

- `Device`: identity, the streams it offers, `open()`, `start(sink)`, `stop()`, `settings_snapshot()`
  (read-only). No setter in the interface; configuration (section 3, third gate) is a separate interface
  that adapters implement only when it is approved.
- `StreamSink`: `image(stream, timestamps, buffer, encoding)`, `imu(stream, timestamps, gyro, accel)`,
  `cloud(stream, timestamps, points)`.
- `Recorder`: a sink that writes the ASL layout and the manifest, with bounded queues and dropped-frame
  counters (dropping is reported, never silent).
- Adapters, each its own library and build option: `pylon` (Basler, native SDK), `openrtk330`
  (native protocol over serial/Ethernet), later LiDAR SDKs (e.g. Ouster SDK). A `ros2` adapter
  (subscribing to the existing driver topics) is possible but not preferred (owner: native SDK).
- `ReplayDevice`: plays a dataset at real time through the same interface; used by tests and by the
  capture windows today.

Alternative considered: adapters as `apps`-level plugins. Simpler layering, but the engine's capture
sessions could not drive a device, and the CLI and GUI would duplicate the capture logic. Not chosen.

### 3. Three gates, all off by default

1. **Build:** `MSCAL_WITH_PYLON`, `MSCAL_WITH_OPENRTK330`, … default OFF; CI builds without them.
2. **Run time, hardware enabled:** a machine-level setting that only the owner turns on. Without it, no
   adapter is loaded and nothing is opened or enumerated (enumeration counts as operating hardware).
   The GUI shows replay sources only and says why.
3. **Configuration:** writing device settings sits behind a further switch, off until the owner approves
   specific settings. Until then mscal records the settings, never changes them.

Tests use `ReplayDevice` only. Hardware tests are manual, labelled real-hardware tests, run by the owner
or with the owner's authorisation.

### 4. Time

Each sample carries the device timestamp (when the device provides one) and the host receive time
(monotonic + UTC at start). The manifest names the clock domain of each. Camera–IMU time shift
calibration depends on how the clocks relate; **open questions** for the rig: whether the Basler is
hardware-triggered (and by what), whether the OpenRTK330 timestamps are GNSS time, and whether PTP or
another sync is available on the Jetson.

### 5. Live capture windows

The per-kind capture sessions (section 6) take their frames from a `Device`. With hardware disabled they
use `ReplayDevice`; with it enabled, a live adapter. The window records while showing the quality
indicators, then imports the recording and creates the task.

### 6. Now, without hardware (proceeds)

- **rosbag2 → ASL offline conversion** (`scripts/convert`), as for ROS 1: the rig's existing recordings
  become datasets. Message timestamps (`header.stamp`) are used, not bag receive times; image encodings
  handled by name (others refused); IMU units checked on static data.
- **Per-kind capture sessions over replay** (engine), each with its own quality indicators derived from
  the kind's existing check thresholds (the task's acceptance settings when a task exists): IMU noise
  (elapsed time against the duration check, motion detection, sample-rate jitter), camera–IMU (target
  visibility, rotation per axis against the excitation check, translation), later LiDAR–camera and
  LiDAR–IMU. All four are built (`engine::ImuCaptureSession`, `engine::CameraImuCaptureSession`,
  `engine::LidarImuCaptureSession`, `engine::LidarCameraCaptureSession`, GUI "Review recording…"). A full bar means "this aspect meets its check", never "passed".

### 7. A trial of the camera without ROS (added 2026-12-25)

Owner, 2026-12-25: a trial build that takes the Basler's pictures directly; the ROS 2 topics stay the usual source (ADR-0008), and the IMU over UART is
not built. Command line only (`docs/devices.md`, "A camera read directly"). Gate 2 gets a second file that names the one camera (accepted by the
owner on 2026-12-28): permission to listen to topics is not permission to open a camera.

## Consequences

- Live data and recorded data share one path after the recording; nothing downstream changes.
- The device layer is testable without hardware (`ReplayDevice`), and nothing touches hardware until the
  owner turns gate 2 on.
- New dependencies (pylon SDK, vendor protocols) stay optional and out of the default and CI builds.
- Decided (2026-10-28): the layer (section 2), Basler first via the pylon SDK.
- Time base until synchronisation is confirmed: the Recorder writes the host receive time of every
  stream into `data.csv` (one base) and keeps device timestamps beside it; the devices' own time is used
  only when every stream declares one known clock (`docs/timing.md`).
- Open: the rig's timing (`docs/timing.md`, questions 1–8) and when hardware may be enabled.
