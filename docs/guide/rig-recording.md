# Calibrating from a rig recording (ROS 2 bag)

How to get from a recording of the rig's ROS 2 drivers (`ros2 bag record -s sqlite3` of `/basler/image_raw`,
`/openrtk330/imu/data_raw`, `/openrtk330/gnss/fix`) to calibrations in mscal, without operating any
hardware. Everything here works on a copy of the recording on the development PC.

**Status (2026-12-11):** the flow is tested on synthetic bags only (`tests/e2e/test_convert_rosbag2.py`;
`tests/e2e/test_rig_system.py` runs it end to end with a known answer: intrinsics and camera–IMU windows of one
bag, an IMU clock 15 ms ahead, corners beyond the intrinsics' validated area of use, export and import back). The
existing 34 GB recording is a candidate for the first real-data run; it is not yet known whether it contains
the target and enough rotation.

## 0. Before you start

- **Copy the recording to the PC yourself** (it stays on the Jetson until you do; mscal never connects to the
  Jetson). Example: `rsync -a jetson@<jetson-ip>:rosbag2_2026_09_23-11_05_32 <dir on the PC>`.
- The tools need the `rosbags` Python package (`pip install --target <dir> rosbags`, passed as `--pkgs <dir>`).
- **What to expect from the 34 GB recording** (estimate, the survey measures it): `bayer_bggr8` at 1280 × 1024 is
  1.3 MB per frame, at 20 frames/s about 26 MB/s, so 34 GB is roughly 20–25 minutes. **IMU noise needs about 2 h
  at rest** (check `duration_s`, 7200 s): this recording cannot provide it unless the survey shows a long static
  stretch. Camera intrinsics and camera–IMU need the target in view.

## 1. Survey the whole recording (minutes, no image data read)

```
python3 -I scripts/convert/rosbag2_survey.py --pkgs <rosbags dir> --bag <bag dir> \
    --image /basler/image_raw --imu /openrtk330/imu/data_raw --json survey.json
```

It prints the duration and rates; the header stamp minus the receive time for each topic (the camera and the
IMU stamps come from different clocks on this rig, see below); the longest stretch at rest against the IMU
noise duration; and **camera–IMU candidate segments**: consecutive 10 s windows whose rotation excitation
(over every IMU sample) reaches 0.2 rad/s and that have frames, each with the converter command. A window below
the threshold cannot pass camera–IMU; one above it still needs the target in view (step 4).

## 2. Convert the windows you need

```
python3 -I scripts/convert/rosbag2_camera_imu.py --pkgs <rosbags dir> --bag <bag dir> --out <window dir> \
    --image /basler/image_raw=cam0 --imu /openrtk330/imu/data_raw=imu0 --start <s> --duration <s>
```

- For **camera–IMU**: a candidate segment from the survey.
- For **camera intrinsics**: a window where the target is moved over the whole image, **including the edges
  and corners** (validator 1.2 requires corners near the edge of the image: `radial_coverage`). Add `--every 5`
  to keep fewer frames.
- Bayer images (`bayer_bggr8`) are kept as recorded, one channel; `sensor.yaml` states the pattern and mscal
  converts when it reads them. `--debayer` writes colour images instead.
- A **16-bit stream** (`mono16`, `bayer_*16`) states only its container: ROS does not say how many bits the sensor
  filled. mscal scales a stored value to 8 bit by the stated depth, so a 12-bit stream called `mono16` would be read
  16x too dark. The converter measures the largest value of each 16-bit stream and refuses one whose values fit in
  10 or 12 bits until `--bits /topic=10|12|16` says what it is; the depth and the measured maximum go into
  `sequence.json`. Check the camera's own setting rather than guessing.
- A **thermal camera** (`mono16`, often hundredths of a kelvin) has a few hundred steps between a board's squares; the step to
  8 bit takes them away and no board is found. `--stretch /topic` writes each picture in 8 bit by a straight line of its own
  (`stretch.csv` has both ends). Which board such a camera needs: `docs/evidence/thermal_intrinsics.md`.
- The converter refuses stamps that go backwards (a stepped clock) unless `--allow-nonmonotonic`, and writes a
  stamp report into `sequence.json`.

**"The bag is damaged".** Since converter 1.5 a bag that was not closed or not copied whole is refused before anything is written, also one with only
a camera and an IMU. Version 1.4 converted a bag with a `.db3-wal` left over without the messages in that file, and did not say so. The sentence names
the reason: no or an empty `metadata.yaml`, a `.db3` shorter than its own header says, or a `.db3-wal` file left over, which holds messages that would
not be read. First copy the bag again from where it was recorded, after the recording was stopped. If that is all there is, `--damaged` reads what is
readable. A bag that was closed and then copied is not refused.

### A bag with a LiDAR

```
python3 -I scripts/convert/rosbag2_camera_imu.py --pkgs <rosbags dir> --bag <bag dir> --out <new dir> \
    --lidar /ouster/points=lidar0 --imu /openrtk330/imu/data_raw=imu0 --image /basler/image_raw=cam0
```

Tested on synthetic bags and on another Ouster's recording, not yet on the rig's. Before it writes anything the converter looks at the first
messages, and stops with a sentence that names what to do:

| It says | What to do |
|---|---|
| the streams' clocks differ | `--common-clock`: every sensor keeps its own stamps, and each stream is moved by one constant so that they fit. `--keep-clocks` leaves them; LiDAR + IMU cannot use that when they are more than 0.1 s apart |
| the header stamps stand still | `--use-receive-time /openrtk330/imu/data_raw` takes the time the messages came. Less exact |
| no time for each point, no ring | Record with the driver's `point_type` `original` or `native`. `--point-time-zero` and `--no-ring` go on without |
| no field 'intensity' | `--intensity-field signal` |
| the bag is damaged | See below. `--damaged` reads what is readable, and the folder then says so |

- **Intensity 0 everywhere** is reported: the Ouster profile `RNG15_RFL8_NIR8` has no signal. `--intensity-field reflectivity` takes the reflectivity.
- **Faulty scans** are named at the end and left out of the recording.
- **Size.** 2.1 GB (128 rows at 10 Hz, 1920x1200 pictures at 20 Hz, 20 s, synthetic) took 17 s and 29 s in two runs on the development PC while it was
  busy with other work, 0.2 GB of memory, and gave 1.4 GB. By that, eight minutes need about 7 to 12 minutes and 34 GB of disk there. On the Jetson it
  is not measured.

### The LiDAR in an .osf file

```
python3 -m pip install --only-binary=:all: --no-deps --target <ouster dir> ouster-sdk==2.0.0     # once
python3 -I scripts/convert/rosbag2_camera_imu.py --pkgs <rosbags dir> --ouster-pkgs <ouster dir> --out <new dir> \
    --lidar-osf scans.osf=lidar0 --bag <bag dir> --imu /openrtk330/imu/data_raw=imu0 --osf-same-computer --common-clock
```

With **`--osf-same-computer` you state that the `.osf` and the bag were recorded on the same computer at the same time.** The file does not say so itself.
If it is not true, the LiDAR's times are wrong and nothing can notice it, except when the two have no time in common. Without a bag, leave out `--bag`,
`--imu` and this option.

| It says | What to do |
|---|---|
| does not say on which computer it was written | `--osf-same-computer` if that is true. `--keep-clocks` only if every sensor keeps the time of day itself (PTP, or sync pulse with NMEA) |
| No common time | The two do not belong together, or the computer's clock was not set |
| 37 s, 18 s | The clocks keep different time scales (TAI, GPS). `--common-clock` with `--osf-same-computer` brings them together |
| no 'intensity' | `--intensity-field reflectivity` |
| is damaged | Copy it again. `--damaged` reads what is readable |

### A bag with an Ouster's raw packets

When the bag has `/ouster/lidar_packets` and no `/ouster/points`:

```
python3 -I scripts/convert/rosbag2_camera_imu.py --pkgs <rosbags dir> --ouster-pkgs <ouster dir> --bag <bag dir> --out <new dir> \
    --lidar-packets /ouster/lidar_packets=lidar0 --imu /openrtk330/imu/data_raw=imu0
```

`ouster-sdk` is installed as for an `.osf`. **Record the topic `/ouster/metadata` too:** without it the packets cannot be read. The LiDAR's own IMU can come
along with `--imu /ouster/imu_packets=imu1`.

| It says | What to do |
|---|---|
| the bag has no /ouster/metadata, or it has no message | Record again with that topic, from before the driver starts |
| scans lack more than a tenth of their columns | One at the start and one at the end are normal. Many in between: packets were lost while recording |
| the sensor was set differently within the recording | Record again; do not change the sensor's settings while recording |
| the streams' clocks differ | As for clouds: `--common-clock` |

## 3. Import and check the time quality

```
mscal dataset import <window dir> --reader euroc_asl --bind cam0=<camera sensor> --bind imu0=<imu sensor>
mscal dataset timing latest
```

mscal keeps the timestamps as recorded and never assumes the camera and the IMU are synchronised (owner
principle, `docs/timing.md`). The report lists gaps, stamps that do not increase, interval jitter and the
converter's findings. On this rig (device software snapshot, not confirmed on the device) the camera is stamped
with the Jetson's clock and the IMU with GNSS time: expect an offset between them.

- Offset 50 ms … 1 s: set the camera–IMU task's `max_shift_s` as the report says (camera–IMU estimates a constant
  offset within it and checks it between the halves).
- Offset over 1 s, or IMU stamps that jump: the sensor system must provide consistent time (e.g. a GNSS fix
  before recording); mscal does not change clocks or sensor settings.

## 4. Review the window for camera–IMU

```
mscal review camera-imu latest --target <target yaml or JSON> --every 2
```

Target visibility and rotation per axis while the target is in view, against the camera–IMU checks (the same
indicators as the GUI's "Review recording…"). `enough: no` (exit 3) comes with hints (e.g. which axis to rotate
more). A full indicator is not a calibration result.

## 5. Calibrate

- **Camera intrinsics** (default model, no k3): `mscal task create --sensor <camera> --dataset <intrinsics window> --target <target>`,
  `mscal run latest`, `mscal validate latest`, `mscal adopt latest`. If the target never reached the outer part
  of the image, `radial_coverage` fails; either record again with the target near the edges and corners, or
  declare the radius you use (`mscal task acceptance <task> --threshold radial_coverage=<px>`): the result is
  then validated, and exported, as "within r ≤ … px" only.
- **Camera–IMU**: `mscal task create --kind camera_imu --sensor <camera> --sensor <imu> --dataset <camera-IMU window> --target <target> [--set max_shift_s=<s>]`, run, validate.
- **Known limits of this rig's recordings** (snapshot): the default camera launch uses **automatic exposure**;
  camera–IMU needs fixed exposure (the exposure middle moves otherwise, see `docs/timing.md`). The image is
  flipped in the camera (`reverse_x/y`): check the colours of a frame once in a review window (a wrong pattern
  swaps red and blue, or gives a checked texture when green is misplaced).

To compare with what the rig was configured with: CameraInfo and `/tf_static` of a bag, if it has them, can be kept
as external parameters (`docs/interchange.md`, "From a bag").

Evidence from this flow on the rig's recording is **real-data evidence (recorded data; no hardware operated)**.
