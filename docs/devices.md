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
| `make_replay_device(path, reader)` | plays a recorded dataset (any reader: ASL, KITTI, ...) in timestamp order | none |
| `make_mock_device(options)` | simulated rig: camera, IMU, LiDAR with their own clocks (offset, drift, jitter, latency, drops) | none |
| ROS 2 recordings | converted offline to ASL (`scripts/convert/rosbag2_camera_imu.py`), then replayed or imported | none |
| `open_hardware("pylon", serial, policy)` | Basler camera through the native pylon SDK (first adapter) | **disabled** (see gates) |

A `ros2` adapter (subscribing to driver topics) would fit behind its own build option later; it is not
planned now (owner: native SDKs for live sensors).

## Gates (all closed by default)

1. **Build:** an adapter is compiled only when its option is on (`MSCAL_WITH_PYLON`, default OFF; off in
   CI and in the ARM64 container).
2. **Hardware enabled:** a machine-level file only the owner creates; mscal never writes it.
   `$MSCAL_HARDWARE_POLICY`, else `$XDG_CONFIG_HOME/mscal/hardware.json`, else
   `~/.config/mscal/hardware.json`:
   `{"schema": "mscal.hardware_policy/1", "hardware_enabled": true}`. Missing, unreadable or malformed
   means closed. While closed, no adapter is loaded and nothing is opened or enumerated.
3. **Configuration:** writing device settings. Not implemented: the `Device` interface has no setters;
   devices are observed (settings snapshot), never configured.

`mscal devices` prints the state of the gates without touching hardware.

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

**Time base** (see `docs/timing.md`): by default `data.csv` holds the host receive time of every stream
(one base), and each device's own timestamps go to `<stream>/device_stamps.csv`
(`written,device,host receive`). `--time-base device` writes the devices' own timestamps and is refused
unless every stream declares the same known clock.

**Drops:** samples are queued (bounded) and written on the recorder's thread. A live source never
waits: a full queue drops the sample and counts it. Sources that are not real time (replay as fast as
possible, simulation) wait instead. Counts per stream are in the manifest and in `mscal record`'s output.

### `capture.json` (schema `mscal.capture/1`)

| Field | Meaning |
|---|---|
| `software` | name, version |
| `started_utc`, `finished_utc` | |
| `device` | adapter, vendor, model, serial, firmware, transport |
| `settings_snapshot` | read-only settings at capture time (as the device reports them) |
| `time_base` | `data_csv` (`host_receive` or `device`), `clock_domain`, description, anchors (steady and UTC ns) |
| `streams[]` | name, kind, nominal rate, `device_clock`, `device_stamps` file, received / written / dropped_queue / dropped_time |
| `dropped_total`, `queue_capacity`, `error` | |

The ASL reader reports the recording's time base from `capture.json` (dataset record `time_base`), and
fingerprints the manifest with the data.

## Evidence

Synthetic tests only (`tests/unit/test_devices.cpp`): gates closed and fail-closed; replay → record →
import byte-identical with the dataset's time base; mixed device clocks refused on device time; host
receive time with each device clock beside the data (the simulated 30 ppm drift recovered from
`device_stamps.csv`); drops counted and consistent with the files; a recording opened by the existing
IMU review session; a real-time source stopped at its duration. No hardware was enumerated, opened or
configured.
