# Timing: what the calibrations need, what mscal records, what is still unknown (2026-10-28)

The rig's timing has **not been confirmed**. mscal does not assume that the Basler camera is
hardware-triggered, that the OpenRTK330 timestamps are GNSS-synchronised, or that PTP is available.
This page states the requirements, derived from the algorithms as implemented, and the information
needed from the owner before any hardware synchronisation is implemented.

## What each calibration needs from timestamps

| Kind | Uses | Requirement | Estimated by the calibration | Checked |
|---|---|---|---|---|
| Camera intrinsics | frames only | none (frames are independent) | — | — |
| IMU noise (Allan) | one IMU's sample times | near-uniform sampling of one clock; Allan deviation assumes a fixed rate | — | `rate_jitter` ≤ 0.2 (max \|dt − mean dt\| / mean dt) |
| Camera–IMU | frame times + IMU times on one time base | the camera–IMU offset is **constant** over the recording; the camera stamp marks the same point of every exposure | a constant offset `timeshift_cam_imu` within ±`max_shift_s` (0.1 s), from the correlation of angular rates | `segment_timeshift_diff` ≤ 5 ms between the halves (Required); `timeshift_margin` ≤ 0.8 of the window (Advisory) |
| LiDAR–IMU | scan times, per-point times after the scan stamp (deskew), IMU times on one base | constant offset; per-point times on the LiDAR's own clock are enough for deskew | constant `timeshift_lidar_imu` within ±0.1 s | `segment_timeshift_diff` ≤ 5 ms |
| LiDAR–camera | one camera frame + merged scans of a static scene | none while the scene and rig are static | — | — |

Consequences:
- **Drift** between two free-running clocks is not modelled. A relative drift of D ppm over a recording
  of L s moves the offset by about D·L/2 between the halves: 50 ppm over 120 s is 3 ms, inside the 5 ms
  check; 100 ppm over 120 s (6 ms) fails it. Longer recordings need either a common clock or a drift
  correction.
- **Exposure:** with a fixed exposure any constant convention (start, middle, end of exposure) ends up in
  the estimated offset. With auto-exposure, a stamp at the start of exposure moves the middle of the
  exposure by half the exposure change; fixed exposure (or mid-exposure stamps) is needed for camera–IMU.
- **Jitter:** host receive times carry transport jitter (USB, serial, network, scheduling). In the
  simulated test (`Devices.ARecordingFeedsTheExistingReviewSession`, synthetic), 0.5 ms receive jitter on
  a 200 Hz IMU gives a `rate_jitter` ratio of 0.275, which fails the IMU noise check: IMU noise needs the
  IMU's own sample times (or a fixed-rate counter), not receive times.

## Clock domains a recording can contain

| Domain | Example | Shared with other devices? |
|---|---|---|
| Host receive (steady clock) | time the Jetson receives a frame or an IMU packet | yes (one host), with each device's latency and jitter in it |
| Device, free-running since power-on | Basler timestamp counter; an IMU's internal counter | no |
| PTP-disciplined device clock | GigE cameras with IEEE 1588; a PTP grandmaster on the network | yes, within PTP accuracy |
| GNSS time | GNSS week / time of week from a receiver with a fix | yes, when every device is tied to it (e.g. via PPS) |
| Trigger | frames exposed on a trigger edge whose time is known from the trigger source | yes, on the trigger source's clock |
| Dataset | a recording's own time base (EuRoC, KITTI, a converted bag) | as the dataset states it |

## What mscal does now, without any of these assumptions

- **Recorder** (`devices::Recorder`, `docs/devices.md`): `data.csv` of every stream is on **one** base,
  the host receive time (steady clock, anchored to UTC at the start). Each device's own timestamps are
  kept beside it in `<stream>/device_stamps.csv`, and `capture.json` names each stream's device clock
  ("unknown" until confirmed). Recording on the devices' own timestamps is refused unless every stream
  declares the same known clock (a replayed dataset qualifies; the simulated camera + IMU rig does not).
- **Calibration** then estimates the constant part of the camera–IMU (or LiDAR–IMU) offset, latency
  differences included. Jitter stays in the data; drift is caught by the halves check, not corrected.
- **Imported recordings:** the dataset record keeps the reader's time base (`capture.json` for mscal
  recordings, "unknown" for plain ASL folders).
- **rosbag2 conversion** (`scripts/convert/rosbag2_camera_imu.py`) uses each message's `header.stamp`. What
  clock that is depends on the ROS 2 driver (host time at receipt, or a device time converted by the
  driver); it is not known for the rig's drivers yet.

## Setups and what each would allow

| Setup | Time base for calibration | What remains to estimate | Needs |
|---|---|---|---|
| A. Free-running, host receive times (works today) | host receive | constant latency difference | short recordings (drift), stable load; IMU noise not reliable |
| B. Free-running, device timestamps mapped to the host (offset + drift fitted per device) | host, mapped | residual constant offset | device stamps in the recording (kept today) and a mapping step (not implemented) |
| C. Hardware trigger | trigger source clock | trigger-to-exposure delay | the trigger source, edge, and recorded trigger times |
| D. PTP | PTP | small residual | PTP-capable camera (USB3 cameras have none), grandmaster, hardware timestamping on the Jetson |
| E. GNSS time + PPS | GNSS / UTC | small residual | GNSS fix during calibration (often absent indoors), PPS wired to the devices |

## Information needed from the owner (before implementing hardware synchronisation)

1. **Basler camera:** model, interface (USB3 or GigE), firmware; whether frame timestamps or chunk data
   are enabled; which instant the camera timestamp marks for this model.
2. **Trigger:** free-run or triggered. If triggered: the source (OpenRTK330 output, Jetson GPIO, external
   generator), line, edge, and whether trigger times are recorded anywhere.
3. **Exposure:** fixed or automatic, and the exposure time used for calibration recordings.
4. **OpenRTK330:** interface (UART, Ethernet, CAN), output protocol and IMU rate; what its timestamp field
   is (GNSS time of week, internal counter, PPS-aligned); whether it has a GNSS fix where calibration
   is recorded.
5. **Jetson:** whether ptp4l / phc2sys, chrony or NTP run; whether the NIC does hardware timestamping;
   whether a PPS input is wired.
6. **ROS 2 drivers on the rig:** what `header.stamp` is set to in the pylon ROS 2 wrapper and in the
   OpenRTK330 driver (receive time, or device time converted).
7. **A short excerpt** (30–60 s, rig rotating about every axis, target in view) of an existing rosbag2
   recording with both topics, to measure the camera–IMU offset and jitter offline (real-data evidence,
   no hardware operated).
8. **LiDAR (later):** the planned model and its PTP / PPS support.

Until these are answered, hardware stays disabled (`mscal devices`), recordings use host receive time,
and the device clocks are recorded as "unknown".
