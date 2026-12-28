# Devices and recording (ADR-0007)

Data acquisition is separate from the calibration algorithms and the GUI. Every source of sensor data
is a `devices::Device` that pushes samples into a `devices::StreamSink`; the `devices::Recorder` is the
sink that writes an ordinary dataset folder. Calibration always reads such a recording, never a live
device, so recorded datasets, converted ROS 2 recordings and (later) live sensors go through the same
tasks, review windows, validators and viewers.

```
core -> model -> store -> data/targets -> devices -> algorithms -> engine -> apps
```

## Sources

| Source | What it is | Hardware |
|---|---|---|
| `make_replay_device(path, reader)` | plays a recorded dataset (any reader: ASL, KITTI, ...) in timestamp order. `recorded_stamps` (the page's "Recording" source and `mscal collect --replay`): an mscal recording comes with the stamps its devices gave and as late as it came then | none |
| `make_mock_device(options)` | simulated rig: camera, IMU, LiDAR with their own clocks (offset, drift, jitter, latency, drops) | none |
| ROS 2 recordings | surveyed (`scripts/convert/rosbag2_survey.py`), converted offline to ASL per window (`scripts/convert/rosbag2_camera_imu.py`), then replayed or imported; flow in `docs/guide/rig-recording.md` | none |
| `open_hardware("ros2", selector, policy)` | camera and IMU topics of running ROS 2 drivers, listening only | **disabled** until the owner's policy file (see gates) |
| `open_hardware("pylon", serial, policy)` | Basler camera through the native pylon SDK, without ROS (`--pylon`; a trial) | **disabled** until a second file of the owner's names the camera (see gates) |

## ROS 2 topics (ADR-0008)

`open_hardware("ros2", ros2::to_selector(options), policy)` listens to an Image and an Imu topic of drivers that
already run; the simple page of the GUI and `mscal collect --ros2` use it. It starts
`/usr/share/mscal/ros2/mscal_ros2_stream.py` once per topic with the machine's ROS environment (`/opt/ros/*`). The
listener has one subscription, publishes nothing, and reads and changes no driver setting; it ends with mscal. It
subscribes as rosbag2 does: reliable when every publisher of the topic offers it when the listening begins, else best
effort; best effort loses pieces of large pictures. `settings_snapshot.reliability` of the recording says which. A driver
that comes back during a recording with less than it offered before is no longer heard, and the page says it is silent. `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY` of the environment are used; only when they are not set (e.g. started
from the desktop) the page's Settings apply. Host time is `CLOCK_MONOTONIC` when the message reaches the listener;
`header.stamp` is kept as the device time, its clock "unknown".

Tests never open a real topic: a fake listener, and where ROS 2 is installed the real listener with a fake driver on
its own ROS domain of the same machine.

## Gates (all closed by default)

1. **Build:** an adapter is compiled only when its option is on (`MSCAL_WITH_PYLON`, `MSCAL_WITH_ROS2`;
   default OFF). The ARM64 package has `MSCAL_WITH_ROS2` on and no pylon adapter.
2. **Hardware enabled:** a machine-level file only the owner creates; mscal never writes it.
   `$MSCAL_HARDWARE_POLICY`, else `$XDG_CONFIG_HOME/mscal/hardware.json`, else
   `~/.config/mscal/hardware.json`:
   `{"schema": "mscal.hardware_policy/1", "hardware_enabled": true}`. Missing, unreadable or malformed
   means closed. While closed, no adapter is loaded and nothing is opened or enumerated.
   This file lets mscal listen to ROS 2 topics. **To open a camera itself mscal needs a second file beside it, `camera.json`**, which also only the owner
   creates and which names that one camera (accepted by the owner on 2026-12-28):
   `{"schema": "mscal.camera_policy/1", "adapter": "pylon", "serial": "<serial number>"}`. Alone it opens nothing. A file of its own, because 0.2.0~rc1 and older read only
   version 1 of the first one and would close the ROS 2 source as well.
3. **Configuration:** writing device settings. Not implemented: the `Device` interface has no setters;
   devices are observed (settings snapshot), never configured.

`mscal devices` prints the state of the gates without touching hardware.

## A camera read directly: Basler (pylon)

Built only with `-DMSCAL_WITH_PYLON=ON` (pylon SDK under `/opt/pylon`); not in CI and not in the ARM64 package.
**Run with the SDK's emulated camera only, never against hardware.** A trial (owner, 2026-12-25): the pictures without the ROS 2 topics, on which 8 to 10 % of them
were lost on the rig (KI-54). That it cures the loss is not shown. The ROS 2 source stays as it is.

```
mscal record --pylon --duration 120 --out <dir>
mscal collect camera --pylon --target <board>
```

Only the command line has it, and only for the camera alone. The camera is the one that `camera.json` names (gates, above); `--serial` may repeat it.
Only one program can hold the camera: its ROS driver is stopped first, by its owner. The first lines show flip, exposure and whether it is
automatic, frame rate, trigger and pixel format, so that a camera that is not as its driver leaves it is seen at once.

- **Where the code is.** `src/devices/src/native_camera.cpp` has everything but the calls into the SDK, always compiled and tested with a
  made-up camera; `pylon_device.cpp` has those calls.
- **What is written to the camera.** By mscal: no setting. The SDK's default configuration, which writes trigger, compression, component and
  acquisition mode and probes the packet size, is removed before the camera is opened. By the SDK, as its headers say: "start acquisition" and "stop
  acquisition"; and it takes control of the camera while it is open. Whether it writes more is not stated there and not known without a camera. To find the
  camera mscal gives the SDK the serial number and no kind of connection, so the SDK searches every kind it has: USB, and the network with a broadcast. Only
  the camera with that serial is opened. mscal raises the number of picture buffers in the computer's memory to 30.
- **Pictures** are recorded as the sensor delivers them: Mono and Bayer frames 8-bit, or 10 / 12 / 16-bit values in 16-bit pixels; packed formats unpacked, values unchanged;
  nothing is demosaiced. The pattern and depth come from each frame's own pixel type. Only formats that are neither (RGB, YUV) become BGR. Not
  confirmed without the camera: whether the pixel type accounts for a flip (`ReverseX/Y`; Basler's documentation says that it does on many models, and that on others
  the pattern does not change), and packed formats with row padding (refused and counted).
- **Stamps** are the camera's counter, converted to ns with the tick frequency it states (`GevTimestampTickFrequency`; without it 1 GHz, as in Basler's table for all
  models but some GigE ones). Unit and epoch stay "unconfirmed" until seen on the real camera.
- **Losses are counted three ways**, and none alone is complete: gaps in the stamps (`missing_by_stamps`), gaps in the camera's own picture numbers
  (`lost_transport` and `device_report`; GigE counts 1 to 65535 and starts again), and what the SDK says. A failed picture has a number, so it is missing by the
  stamps and not by the numbers. Pictures missing after the last one are in no count: hence `expected_by_rate` and `last_picture_before_stop_s`.
- **It ends by itself and says why** (state `stopped`): no picture for 5 s after the start (naming the trigger it waits for), none any more for 10 s, the camera gone, or
  20 failed calls in a row.
- **It does not start** when the camera is set to send one picture and stop (`AcquisitionMode` other than Continuous): the setting that the SDK's default
  configuration would write, and mscal does not.
- **Settings** are read at the start (`settings_snapshot`) and at the end (`settings_changed`). The trigger's values are those of the selected trigger only: selecting another would be a
  write. A driver may set the camera on every start and put nothing back; after a power cut the camera starts with its own stored set, so it may then look
  different.

`pylon::sdk_calls()` counts the calls that start something in the SDK. Test (`test_devices_pylon`, only in that build): with the gate closed, `open_hardware` and
`make_device` refuse and the counter stays 0. Tests never pass an open policy to an adapter build.

**With the SDK's emulated camera** (`tests/emulation/run.sh`, by hand; allowed by the owner on 2026-12-28; synthetic): a program of its own, in no package and not in the
suite, with the adapter's code and its own way past the gate. It asks for the emulated kind only and refuses to run where there is a network or USB, so it
runs in a container without. With SDK 12.2.1 on x86 and with the rig's 7.4.0 on emulated ARM64, shown: open, settings, Mono 8 / 16, Bayer and RGB, a failed picture counted in the SDK's words, a trigger nobody gives, a setting that
changes, a stall of 1 s without and of 4 s with a loss (30 buffers), the end of the grabbing, opening again. It found that a camera set to `SingleFrame` gave a "complete"
recording with one picture. **Not shown, because the emulator gives neither: picture numbers and stamps**, nor a cable pulled out.

Found while building it (2026-10-28): the default `test_devices` gate test, run once in the pylon
build, passed a test-only open policy to `open_hardware`, which constructed (not opened) a device
object. No `PylonInitialize`, enumeration or camera access happened (those are only in `open()`). The
test now skips that case in adapter builds, and the adapter creates its camera object only in `open()`.

Corrected 2026-12-25, before any use: the first adapter counted failed pictures but never recorded the count (the snapshot is taken before the start), did not
notice a camera that went away, and wrote ticks where the file means ns.

## Recording

```
mscal record --replay <dataset> [--reader auto] --out <dir> [--speed 0|1] [--time-base host|device]
mscal record --mock [--duration 5] --out <dir>
mscal dataset import <dir> --reader euroc_asl --bind imu0=<sensor> --bind cam0=<sensor>
```

The output folder is the ASL layout mscal reads (`mav0/<stream>/data.csv`, images and scans under
`data/`; IMU streams are named `imu*`) plus `capture.json`. Images that arrive as files (PNG, JPEG) are
written as they are, so a recording of a replay is byte-identical; raw pixels are written as PNG; scans
as `.xyzit` (with per-point times) or `.bin`.

### Pixel formats: recorded raw, converted when read (2026-12-15, `mscal.capture/3`)

A camera stream keeps the pixels the sensor delivered. A Bayer mosaic or a 10 / 12-bit image is stored unchanged
in a one-channel PNG; demosaicing and scaling to 8 bit happen when an image is read, for preview and detection.

- **Names** (ROS spelling): `mono8/10/12/16`, `bayer_{rggb,bggr,gbrg,grbg}{8,10,12,16}`, `bgr8`, `rgb8`. 10 and
  12-bit values sit in the low bits of 16-bit pixels. The camera SDK's own name is kept as `source_pixel_format`.
- **Where it is stated:** `capture.json` (`streams[].pixel_format`) and `mav0/<stream>/sensor.yaml`
  (`pixel_format`), written before the first image; also by the rosbag2 converter; kept in the dataset record.
- **Why it cannot be lost silently:** a mosaic looks like a gray image, and corners detected on it would be
  plausible and wrong. So the Recorder stops on a frame that is not in its stream's stated format; a dataset is
  refused when the format is unknown, does not fit the files, or `sensor.yaml` and `capture.json` disagree; a
  manifest of a later version than this build reads is refused; and every image read in mscal goes through
  `data::read_gray` / `read_bgr` (GUI: `load_dataset_image`), which the test `image_reads` enforces.
- **Ordinary images** (no stated format, or a plain one) are read exactly as before.
- Conversion is OpenCV's bilinear demosaic. Evidence: `docs/evidence/recording_reliability.md`.
- Rehearsal: `mscal record --mock --mock-pixel-format bayer_bggr8 --out <dir>`.

**Time base** (see `docs/timing.md`): by default `data.csv` holds the host receive time of every stream
(one base), and each device's own timestamps go to `<stream>/device_stamps.csv`
(`written,device,host receive`). `--time-base device` writes the devices' own timestamps and is refused
unless every stream declares the same known clock.

**Drops:** samples are queued (bounded) and written on the recorder's thread. A live source never
waits: a full queue drops the sample and counts it. Sources that are not real time (replay as fast as
possible, simulation) wait instead. Counts per stream are in the manifest and in `mscal record`'s output.

### Reliability (2026-12-11, `mscal.capture/2`)

A recording must survive what a field recording meets: a full disk, a failing write, a killed process; a power
loss as far as the design allows (untested). Design (fixed before the code; tests with the simulated rig and replay only):

- **Manifest from the start.** `capture.json` is written when the recording starts with `state: recording` and
  rewritten (atomically) at every flush with the current counts, then at the end with `state` `complete`,
  `stopped` (ended early by a guard, `stop_reason` says why) or `failed` (a write error, `error` says which). A
  folder whose manifest still says `recording` was interrupted.
- **Writes checked.** After every row the stream's `data.csv` and `device_stamps.csv` states are checked; a sample
  counts as `written` only when its file and its rows were written, else as `write_errors` (per stream). The first
  error stops admitting samples (`state: failed`): a recording with a hole is not continued silently.
- **Bounded loss.** The writer flushes the CSV files and rewrites the manifest every `flush_interval_s` (1 s): a
  process crash loses at most that much of the rows (image files may exist without their row; `recover` reports
  them). Power loss: see "Durability" below.
- **Free space.** Before starting and at every flush the free space of the output file system is compared with
  `min_free_bytes` (default 1 GiB); below it the recording stops cleanly (`state: stopped`, `stop_reason`), so the
  disk never fills mid-file.
- **Check and recover.** `mscal record check <dir>` reads the manifest and every stream: rows parse, times increase,
  each image/scan row has a complete file (PNG to its IEND chunk, JPEG to its EOI marker, scans a whole number of
  points), `device_stamps.csv` has a row per row, counts agree with the manifest. It changes nothing.
  `mscal record recover <dir>` is for a folder left in `state: recording` (the process died) or `failed` (a write
  error: rows counted while buffered may not have reached the disk): it keeps the rows complete in both CSV files,
  in time order and with a complete file, rewrites both files, recounts, and records what it dropped (`recovered`);
  `recording` becomes `interrupted`, `failed` stays. Files without a row are reported, never deleted. It refuses
  anything else (complete, stopped, already recovered, version 1). Run it before import: an imported dataset is
  fingerprinted, and a later change shows as a fingerprint mismatch.
- **Import** refuses a folder that needs recovery (`recording`, or `failed` not recovered) and notes `stopped`,
  `failed` and `interrupted` (the dataset record keeps the state as `capture_state`).
- **Simulated pace.** The simulated rig can run in real time (`mscal record --mock --realtime`), so it behaves
  like a live device: it never waits for the writer and drops (counted) when the queue is full.
- **Keeping up with a camera.** PNG encoding of a colour (bgr8) frame takes longer than a 20 Hz frame period on
  one core (measured, `docs/evidence/recording_reliability.md`), so image files are encoded on `encoder_threads`
  threads (default half the cores, 1–4) while the writer commits their rows in arrival order; a frame that cannot
  be written stops the recording after the rows before it. The queue is bounded by samples (`queue_capacity`, 65536) and,
  for images and scans, by bytes (`max_queue_bytes`, 512 MiB), so multi-megabyte frames cannot exhaust the memory of the
  recording computer. A disk that stands still therefore costs pictures after about 11 s at 1920×1200 and 20 Hz, and IMU
  samples only after minutes.
  Raw pixels are written with OpenCV's default PNG path (`png_compression = -1`, the fastest measured).
- **In progress or interrupted.** The Recorder holds an exclusive `flock` on `mav0/` while it records (the
  manifest names the writing process and host). `check` reports such a folder as in progress; `recover` and import
  refuse it. The kernel drops the lock when the process ends, also on a crash, so an interrupted folder is
  recognised as such. A `capture.json` that is not a readable manifest is refused by import.
- **Durability.** Process crash: at most one flush interval of rows lost (tested). Power loss: the CSV files are
  `fdatasync`'ed and the manifest written with `fsync` at every flush, so rows up to the last flush should survive;
  image files are not synced (`recover` drops rows whose file is cut). Power loss is design only, not tested.

Version 1 manifests (no `state`) are still read; they count as complete.

### Rehearsing a rig without hardware: simulated device clocks

`mscal record --replay DATASET --simulate-clock STREAM=offset_s,drift_ppm,latency_s[,latency_jitter_s[,jitter_s]]`
gives a replayed stream its own clock (`simulated:<stream>`): device stamp = offset + (1 + drift)·t + noise, host
receive time = t + latency + half-normal jitter. Samples arrive in host receive order, as from devices that each
have their own clock and transport. Recorded on host receive time, `dataset timing` then fits each device clock
against the time base from `device_stamps.csv` (drift, device stamp at the first sample, receive-time scatter), and
camera–IMU estimates what is left between the streams: the difference of their mean receive latencies. Known-answer
system test: `tests/e2e/test_device_system.py` (evidence: `docs/evidence/device_system.md`).

### `capture.json` (schema `mscal.capture/5`, or `/6` for a camera read directly; `/1` to `/4` still read)

| Field | Meaning |
|---|---|
| `software` | name, version |
| `started_utc`, `finished_utc` | |
| `device` | adapter, vendor, model, serial, firmware, transport |
| `settings_snapshot` | read-only settings at capture time (as the device reports them) |
| `time_base` | `data_csv` (`host_receive` or `device`), `clock_domain`, description, anchors (steady and UTC ns) |
| `streams[]` | name, kind, nominal rate, `device_clock`, `device_stamps` file, received / written / dropped_queue / dropped_time |
| `dropped_total`, `queue_capacity`, `error` | |
| `state`, `stop_reason` (v2) | `recording` / `complete` / `stopped` / `failed` / `interrupted`; why it stopped early |
| `streams[].write_errors` (v2) | samples whose file or rows could not be written |
| `flush_interval_s`, `min_free_bytes` (v2) | the bounds the recording ran with |
| `streams[].pixel_format`, `source_pixel_format` (v3) | what an image stream's stored pixels are; the device's own name for it |
| `streams[].lost_transport` (v4) | samples lost before they reached mscal, as the source counts them (ROS 2: the middleware's `message_lost`); `null`: not known. Not in `dropped_total` |
| `streams[].missing_by_stamps` (v5) | images and scans: how many are missing in the device's own stamps, whoever lost them (`data::StampGaps`, KI-54). `lost_transport` does not know of a picture that the sender's side gave up; it counts among these. `null`: the stamps cannot tell (none, standing still, set back or uneven). Not in `dropped_total` |
| `device_report` (v6) | only for a camera read directly, `null` until it has stopped: pictures delivered, expected, failed, not copied, skipped by the SDK, errors in the SDK's words, `picture_numbers`, `stamp` (ticks per second and where that is from), `sdk_statistics`, `settings_changed`. Every other source writes `/5` as before. 0.2.0~rc1 and older do not open a `/6` recording |
| `recovered` (v2, after `record recover`) | rows dropped (truncated, file missing), files without a row, when |

The ASL reader reports the recording's time base from `capture.json` (dataset record `time_base`), and
fingerprints the manifest with the data.

## Evidence

Synthetic tests only (`tests/unit/test_devices.cpp`; the pylon adapter: refusal path, and the SDK's emulated camera by hand; a camera read directly: `tests/unit/test_native_camera.cpp`, with a made-up camera): gates closed and fail-closed; replay → record →
import byte-identical with the dataset's time base; mixed device clocks refused on device time; host
receive time with each device clock beside the data (the simulated 30 ppm drift recovered from
`device_stamps.csv`); drops counted and consistent with the files; a recording opened by the existing
IMU review session; a real-time source stopped at its duration. No hardware was enumerated, opened or
configured.
