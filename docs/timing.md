# Timing: what the calibrations need, what mscal records, what is still unknown (2026-10-28)

The rig's timing has **not been confirmed**. mscal does not assume that the Basler camera is
hardware-triggered, that the OpenRTK330 timestamps are GNSS-synchronised, or that PTP is available.
This page states the requirements, derived from the algorithms as implemented, and the information
needed from the owner before any hardware synchronisation is implemented.

**Principle (owner decision, 2026-11-04):** time synchronisation is the responsibility of the user and the
sensor system. mscal **keeps** every timestamp as recorded (device and receive times, with their clock
domains), **checks** the time quality (monotonic stamps, gaps, rate jitter, offset and drift between the
streams' clocks: `mscal dataset timing`, the rosbag2 converter's stamp report) and **estimates** the time
offsets a calibration needs (camera–IMU and LiDAR–IMU estimate a constant shift within `max_shift_s`,
up to 1 s). It never assumes that two streams are synchronised and never changes sensor or clock settings.

## What each calibration needs from timestamps

| Kind | Uses | Requirement | Estimated by the calibration | Checked |
|---|---|---|---|---|
| Camera intrinsics | frames only | none (frames are independent) | — | — |
| IMU noise (Allan) | one IMU's sample times | near-uniform sampling of one clock; Allan deviation assumes a fixed rate | — | `rate_jitter` ≤ 0.2 (max \|dt − mean dt\| / mean dt; with samples missing, against the sensor's own interval) |
| Camera–IMU | frame times + IMU times on one time base | the camera–IMU offset is **constant** over the recording; the camera stamp marks the same point of every exposure | a constant offset `timeshift_cam_imu` within ±`max_shift_s` (0.1 s), from the correlation of angular rates | `segment_timeshift_diff` ≤ 5 ms between the halves (Required); `timeshift_margin` ≤ 0.8 of the window (Advisory); `imu_support` ≥ 0.5 (Required) |
| LiDAR–IMU | scan times, per-point times after the scan stamp (deskew), IMU times on one base | constant offset; per-point times on the LiDAR's own clock are enough for deskew | constant `timeshift_lidar_imu` within ±0.1 s | `segment_timeshift_diff` ≤ 5 ms; `imu_support` ≥ 0.5 (Required) |
| LiDAR–camera | one camera frame + merged scans of a static scene | none while the scene and rig are static | — | — |

Consequences:
- **Drift** between two free-running clocks is not modelled in the calculation. Since camera_imu 1.4 it is taken out before, for a
  stream timed by its own clock (setup B below). Otherwise a relative drift of D ppm over a recording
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
- **Lost IMU samples:** over an interval longer than 50 ms the IMU says nothing about the motion, so the frame or scan
  pairs around it are left out, and at least half of the pairs must remain (`imu_support`). Samples lost one by one do
  not matter there, but they raise every white-noise density by 1/√(1 − share missing). Evidence:
  `docs/evidence/imu_loss.md`.
- **Receive times in bursts are not gaps:** on the rig's recording of 2026-12-16 the IMU intervals run from 0.1 to 46 ms
  around a 10 ms mean with nothing missing. "Over 3 times the mean" is therefore not used to say that data is lost.
  Since 2026-12-22 the device's own stamps say it, when that clock runs; the receive times otherwise.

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
- **Which clock times a stream** (camera–IMU since camera_imu 1.4 and camera_imu_rotation 1.3, 2026-12-22; owner's decision: a sensor's own
  stamp, else the ROS header stamp, else arrival). `data::StreamTimes` maps the stamps in `device_stamps.csv` to the host's
  time by a line, one for each stream, when that clock can be used: a stamp for every sample, always increasing, at the host's pace, without a
  jump, and not less even than the arrivals. Otherwise the arrival times stay, and the reason is said. The ROS source keeps one
  stamp per message, the header's, so for it only the last two cases exist; the result then says "by its ROS stamp", because the
  driver does not say whose clock that is. The setting `stream_times` = `arrival` turns it off.
  All reasons for arrival times stand in one table (`data::arrival_reasons()`), with whether each means that the clock failed: a run's record holds only the words.
  The line goes through the earliest arrivals (a sample can come late, not early), so such a stream counts from its *shortest*
  delay, and one on arrival times from its *usual* delay. The estimated offset is the difference of the two that apply;
  `diagnostics.stream_times` has each line and how late samples usually came, to convert it.
  LiDAR–IMU still uses the arrival times.
- **While collecting** (KI-21) camera and IMU are timed by the same rule and line, over what has come so far, counted once a second of the data's time. Two things differ: before 10 s of
  data a stream goes by arrival, and a jump counts only once it has been seen for 10 s, because the rule compares 10 s before with 10 s after and the newest samples have no "after" yet.
  A step over 0.5 s + 1 % of the time so far (0.7 s after 20 s, 1.1 s after 60 s) counts at once: the clock no longer keeps the computer's pace. The 0.5 s leave room for samples that come
  late, the 1 % for a clock that runs fast or slow; both are the run's own limits. A stream that left its stamps for such a step does not go back to them when, as more is allowed with time, the
  step only looks like a jump; when the stamps are clean again (one late burst, no step), it does. Example, a step at 20 s: 0.3 and 0.65 s are suspected first, 0.75 s counts at once and for good. Tests: CollectTest.AClockThatJumpsWhileCollectingIsSuspectedAndThenLeft (0.3, 0.65, 0.75 s at 20 s).
- **Calibration** then estimates the constant part of the camera–IMU (or LiDAR–IMU) offset, latency
  differences included. For a stream on arrival times the jitter stays in the data, and drift is caught by the halves check, not
  corrected.
- **Imported recordings:** the dataset record keeps the reader's time base (`capture.json` for mscal
  recordings, "unknown" for plain ASL folders).
- **rosbag2 conversion** (`scripts/convert/rosbag2_camera_imu.py`) uses each message's `header.stamp`. What
  clock that is depends on the ROS 2 driver; for the rig's drivers see the next section. Since 1.1 the
  converter reports, per stream, the header stamp minus the bag receive time (median, spread, drift in
  ppm) and gaps, refuses stamps that go backwards or repeat (a stepped clock) unless
  `--allow-nonmonotonic` is given, and warns when a camera and an IMU differ by 50 ms or more (the
  camera–IMU shift search covers ±100 ms by default) or drift apart by more than the 5 ms halves check.
  This is a rough indication from the bag, not a time calibration.
- **With a LiDAR in the bag** (converter 1.5, `--lidar`) clocks that differ by more than 0.1 s stop the conversion before it writes. `--common-clock` keeps
  each sensor's own stamps and intervals and adds one constant per stream: the median of receive time minus stamp, for a LiDAR minus the time
  of its last column as well, because a scan is sent when it is complete. The time a message was on its way remains, and so does drift; both constants and
  drift are in `sequence.json`. **A time offset calculated from such a folder holds the difference of these delays.** It cannot be compared with one from
  header stamps, e.g. of an earlier camera + IMU result. An Ouster on its internal oscillator counts from power-on, so it always needs this.
- **With the LiDAR in an `.osf`** (converter 1.6) the same holds, with the times its packets reached the computer that wrote the file. The file does not say which
  computer that was, so `--common-clock` needs the user's statement `--osf-same-computer`; the dataset keeps it.
- **With an Ouster's raw packets** (converter 1.8, `--lidar-packets`) the stamps are always the sensor's own clock, whatever the driver was set to put in its clouds; which clock
  that is stands in `sequence.json` (`timestamp_mode`). `--common-clock` works as above, with one constant for the LiDAR and the IMU of one Ouster: they share a clock,
  and a constant each would part them by the time their packets took.

## What the device software snapshot says (2026-10-29)

Evidence type: **configuration files and static inspection of the installed driver binaries** in the
device software snapshot taken on 2026-10-20 (launch files, parameter files, recorder script, package
list, symbols of the driver binaries; nothing was executed). **Not confirmed on the device**; the camera's
saved user set (UserSet1) is not in the snapshot.

| Question | What the snapshot shows | Confidence |
|---|---|---|
| 1. Camera interface | GigE (firewall rule for GigE Vision control, Basler MAC prefix, GigE MTU parameter). Model and firmware: not in the snapshot. Chunk timestamps: not set by any ROS parameter (UserSet1 unknown) | interface high; rest open |
| 2. Trigger | no trigger parameter anywhere; `frame_rate` 20 Hz, grab strategy "latest image only" (old frames dropped) → free-run (inferred) | medium |
| 3. Exposure | the default launch loads UserSet1 with **automatic exposure and gain** (the systemd service starts the default); an alternative profile with fixed exposure exists | high (UserSet1 limits unknown) |
| 4. OpenRTK330 | UART over a USB-serial adapter, 460800 baud, Aceinna binary packets (raw IMU, GNSS fix, INS); every packet carries GNSS week + milliseconds of week. IMU rate not set by the driver (the monitoring config expects 100 Hz). Fix during calibration: open (RTK corrections configured) | interface/protocol high |
| 5. Jetson time | chrony installed and synchronised (NTP); the driver launch script **steps the system clock** (`chronyc makestep`) at every start. No linuxptp, phc2sys, gpsd or PPS tools installed. NIC hardware timestamping, PPS wiring: open | high for what is installed |
| 6. `header.stamp` | **OpenRTK330 driver:** GNSS week/ms converted to Unix time with a fixed 18 s leap-second offset; no host clock call in the IMU path. **pylon wrapper:** host clock (`now()`) at grab, replaced by the camera's acquisition timestamp only when chunk timestamps are enabled | high (static inspection) |
| 7. Recording excerpt | not in the snapshot; the recorder writes `/openrtk330/imu/data_raw` (`sensor_msgs/Imu`), `/openrtk330/gnss/fix`, `/basler/image_raw` (`bayer_bggr8`) as sqlite3 rosbag2 | — |

Also seen: the driver converts gyro deg/s to rad/s and publishes acceleration in m/s² (the converter's
unit assumption holds; it checks |a| on the static start anyway); images are flipped in the camera
(`reverse_x/y`), whether the published Bayer pattern accounts for the flip is unverified; the two camera
calibrations installed on the device (the DSO one and the ROS camera_info one) differ substantially.

**Corrected 2026-12-25 for the camera (question 6), from recorded data:** its `header.stamp` is the camera's own clock, not the host's `now()`. Evidence: the eleven camera
recordings of 2026-12-22 to 24. In the nine from 12-22 16:51 on, the stamps are 50 ms apart and every step is within 0.2 microseconds of the usual one; a computer's clock read
after the picture arrived cannot be that even. In the two before, 83 and 53 % of the steps are within 0.2 microseconds and the others are off by up to 9 ms, mostly by whole
microseconds. That fits a changing exposure time: until 16:50 that day the driver's limits for the automatic exposure were 8.3 to 33.3 ms, since then 2 to 3 ms (its
parameter file). So the exposure changed that day, not the source of the stamps. They read as UTC in all eleven. What sets the camera's clock to UTC (PTP, or the
owner's build of the driver) is not known. The next paragraph was written before, and for the camera's stamps it holds only where they are the host's.

Consequence for camera–IMU on this rig, unless UserSet1 says otherwise: the camera stamps are on the
**host clock** (NTP-disciplined, stepped at driver start) and the IMU stamps on **GNSS time** — two
clocks (setup F below). Their difference contains the host clock's error against GNSS time; a step or
slew of the host clock during a recording breaks the constant-offset assumption (the halves check
catches a change over 5 ms). Before a valid GNSS time, the IMU stamps may be meaningless (the converter
refuses backwards steps and warns about large offsets). Automatic exposure moves the exposure middle
(see above): camera–IMU recordings need fixed exposure.

## Setups and what each would allow

| Setup | Time base for calibration | What remains to estimate | Needs |
|---|---|---|---|
| A. Free-running, host receive times (works today) | host receive | constant latency difference | short recordings (drift), stable load; IMU noise not reliable |
| B. Free-running, device timestamps mapped to the host (offset + drift fitted per device) | host, mapped | residual constant offset | device stamps in the recording and a clock that runs; done for camera–IMU, 2026-12-22 |
| C. Hardware trigger | trigger source clock | trigger-to-exposure delay | the trigger source, edge, and recorded trigger times |
| D. PTP | PTP | small residual | PTP-capable camera (USB3 cameras have none), grandmaster, hardware timestamping on the Jetson |
| E. GNSS time + PPS | GNSS / UTC | small residual | GNSS fix during calibration (often absent indoors), PPS wired to the devices |
| F. Camera on host clock, IMU on GNSS time (what the snapshot suggests for the rig) | the bag's header stamps (two clocks) | host clock error against GNSS + latency, constant only if the host clock is not stepped or slewed during the recording | GNSS time valid during the recording; no clock step; short recordings; the converter's stamp report checked |

## Information needed from the owner (before implementing hardware synchronisation)

Questions 1–6 are partly answered by the device software snapshot (previous section, not confirmed on
the device); what remains open is noted there.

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
