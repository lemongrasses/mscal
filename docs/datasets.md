# Datasets

Real datasets are never stored in this repository (several are non-commercial). They are
referenced in place: a workspace records the path and a fingerprint, not a copy.

## Location

Set `MSCAL_DATASETS` to the dataset root (e.g. in `scripts/dev.local.sh`). Dataset tests
skip when it is unset. Expected layout (as prepared on 2026-10-22, see the root's
`README.md` and `catalog.yaml`):

```
$MSCAL_DATASETS/
  euroc/calibration_datasets/{cam_april,cam_checkerboard,imu_april}   EuRoC MAV (ASL + bag)
  tum_vi/extracted/exported_euroc_512_16/dataset-calib-{cam1,imu1}_512_16
  tum_vi/extracted/exported_euroc_1024_16/dataset-calib-{cam1,imu1}_1024_16
  tum_vi/extracted/reference/{pinhole-equi-512,pinhole-equi-1024,omni-radtan-512,april_6x6_80x80cm}
  tum_vi/raw/imu_static/dataset-calib-imu-static2.npy
  kitti_raw/extracted/2011_09_26/                                      KITTI calibration drive 0119
  hilti_2021/raw/                                                      Hilti 2021 (ROS 1 bag)
  own/camera_checkerboard_smoke_002/                                    own checkerboard set
  by_task/<task>/                                                       links per algorithm
```

## Readers

| reader | input |
|---|---|
| `euroc_asl` | folder with `mav0/<stream>/data.csv` (+ `data/` images, `sensor.yaml`); TUM-VI exports too |
| `image_folder` | folder of images (or its `images/` subfolder); numeric file names are ns timestamps |
| `kitti_raw` | KITTI raw drive folder: `image_00..03/` and `velodyne_points/` (`data/` + `timestamps.txt`, local time read as UTC); scans `.bin` (float32 x y z i) or `.txt`; `oxts/` not read yet |
| `tum_vi_npy`, `imu_csv` | single IMU files (TUM-VI static `.npy`; CSV t, w, a in SI units) |

## A LiDAR recording from a ROS 2 bag

`scripts/convert/rosbag2_camera_imu.py --lidar /ouster/points=lidar0` (1.5) writes an `euroc_asl` folder; camera and IMU of the same bag go
into the same folder in the same pass. How to call it: [the guide](guide/rig-recording.md#a-bag-with-a-lidar). For each LiDAR:

| File | Content | Read by mscal |
|---|---|---|
| `data.csv`, `data/<ns>.xyzit` | float32 x y z intensity and the time after the scan's stamp in s, for every point with a return | yes |
| `points/<ns>.npy` | the same points in the same order: `place` in the cloud (row = place // columns), `t` in ns as recorded, `ring`, all other fields in their own type | **no**; the research scripts use it |
| `stamps.csv` (every stream) | header stamp and receive time of every message, and its time in `data.csv` | no |
| `driver_metadata.json` | the Ouster driver's metadata, if its topic was recorded | no |

- **Nothing is changed.** Left out are only places without a return; they are counted.
- **Faulty scans are named, kept in `points/` and not in `data.csv`:** a stamp that goes back, points with false times, no
  return at all. False times are times later than 1.5 sweeps, or the time 0 on more points with a return than one column has rows: only the first column
  is measured at the stamp, and today's Ouster driver writes 0 for every time that would lie before it, so such a fault does not show as a wrong number
  (`--point-time-zero` turns this off). They are counted, and each is listed with its reason in `sequence.json`. False times only on places without a
  return do not make a scan faulty: it stays in `data.csv` and is listed as incomplete when more than a tenth of its columns are missing.
- **`sequence.json`** has `"schema": "mscal.sequence/2"` when a LiDAR or `--damaged` was asked for, with the clocks, the choices made and what is known
  of a damaged bag. The form before it has no `schema` and is still what a camera and IMU conversion writes. `mscal dataset timing` reads both, and
  shows the converter's warnings.

**Evidence.** *Synthetic:* `tests/e2e/test_convert_rosbag2_lidar.py`, every point compared with what the bag was made from; the LiDAR + IMU step runs
on the result. *Real Ouster, not the rig's:* the two bags of Koide's LiDAR–camera set (K. Koide, AIST, Zenodo 7777354, CC BY 4.0; 32 rows, no IMU), compared by a
separate script on 2026-12-24: 9 916 269 points identical; 3 of 556 scans faulty. **There is no recording of the rig's LiDAR yet:** its driver version,
point type, clock and 64 or 128 rows from a real sensor are not tested.

### From an Ouster .osf

`--lidar-osf scans.osf=lidar0` (1.6) takes the scans from an `.osf` file, alone or beside a bag's camera and IMU. Same files, same rules, with these differences:

- **Frame.** The points are in `os_lidar`, as the ROS 2 driver sends them by default, or in `os_sensor` with `--osf-frame os_sensor`. `sequence.json`
  (`frame_id`) and `sensor.yaml` name it in every case. A result calculated from the folder is for that frame.
- `points/` has the names of the driver's clouds (`intensity` is the sensor's signal) and the sensor's own number types. A second return is only there.
- `osf_metadata.json` is the sensor's description from the file; it has the serial number.
- `sequence.json` has `"schema": "mscal.sequence/3"`: as `/2`, with `osf` at the stream. Without a bag `bag` is null.
- Not used, and said so: poses and a mounting that another program wrote into the file, the LiDAR's own IMU.

It needs `ouster-sdk` 2.x. Its source is under BSD 3-Clause; the pip wheel is also under Ouster's freeware EULA. It is installed by the user, in a folder of its own;
it is not part of mscal or its package, and nothing is copied from it.

**Evidence.** *Synthetic:* `tests/e2e/test_convert_osf.py`: one scene through a bag and through an `.osf` gives the same points in the same frame.
*Real recordings, compared with the library by a separate script, 2026-12-25:* six files of OS1 sensors with 32, 64 and 128 rows, two whole, of the
others twice 30 s: 194 486 613 points identical in place, time, ring and values. A seventh, without its index, is refused; with `--damaged` 30 s of
it were the same as in its repaired copy. None of the scans compared was faulty, so faults are tested on synthetic files only.
**No `.osf` recorded together with a camera and IMU bag exists yet**, so bringing the two onto one clock is synthetic too. Which OS1 goes on the rig is not known.

### From an Ouster's raw packets

`--lidar-packets /ouster/lidar_packets=lidar0` (1.8) takes the scans from a bag that has the packets (`ouster_sensor_msgs/PacketMsg`) instead of the
driver's clouds. The driver's `metadata` topic must be in the same bag: without the sensor's description packets cannot be read, and the converter
says so. It needs `ouster-sdk`, and frame, fields and number types are as from an `.osf` (above; `--ouster-frame` is `--osf-frame`). Different is:

- **An incomplete scan stays, with the columns that came.** It is in `data.csv` like any other; nothing is filled in. When more than a tenth of its
  columns are missing it is named in `incomplete_scans` with the missing share. A recording begins and ends inside a scan, so its first and last scan are
  nearly always among them. A scan of which nothing came is not there at all: a pause of the LiDAR is a gap in `data.csv`, counted at `stamps`.
- **Times.** Each point has the time of the column it was measured in, as the sensor wrote it. A scan's stamp is the time of its first column *that
  came*, so an incomplete scan can have a later stamp than its sweep began, and a shorter step to the next one.
- **Clock.** Always the sensor's own. Which one that is stands in `sequence.json` as `timestamp_mode`: `TIME_FROM_INTERNAL_OSC` counts from
  power-on, `TIME_FROM_PTP_1588` follows a PTP master, `TIME_FROM_SYNC_PULSE_IN` a pulse. What the driver is set to put in its clouds instead
  (`TIME_FROM_ROS_TIME`, `ptp_utc_tai_offset`) is not in the packets and is not applied. The mode says what was set, not that the sensor was in step.
- **The Ouster's own IMU** is a stream like any other: `--imu /ouster/imu_packets=imu1`, in rad/s and m/s², in its axes `os_imu`. `sequence.json` has its place
  in the sensor by the maker's drawing (`imu_to_sensor_by_design_mm`). LiDAR and IMU of one Ouster share a clock, so `--common-clock` moves both
  by the same constant.
- `sequence.json` has `"schema": "mscal.sequence/4"`: as before, with `ouster_packets` at the streams: packets, packets of a wrong size (left out),
  restarts of the sensor, profile, mode. `driver_metadata.json` is the sensor's description; it has the serial number.

**Evidence.** *Synthetic:* `tests/e2e/test_convert_packets.py`, made-up packets: the same points as the clouds of the same scene, scans with packets left out, both forms
of the IMU's packets, the refusals, and the LiDAR + IMU step on the result. *Real recording, not in the repository, 2026-12-31:* a robot of the owner's with an
OS1-32 (PTP): 954 scans of one bag byte for byte as from a separate script, which uses the same library, so that compares our part and not the
library's; a bag with 17 s of LiDAR in 45 s gave 174 scans, one named as incomplete. Not tried: 64 or 128 rows, two returns, other firmware.

## Licenses

KITTI and Hilti 2021 are CC BY-NC-SA: internal evaluation only, never in the repo or in CI
fixtures. Test fixtures in `tests/fixtures/` are own or synthetic.

## Candidates for KI-3 / KI-2: a target-based LiDAR–camera scene with an independent reference

Owner, 2026-12-16: shortlist before downloading anything large. Surveyed on 2026-12-16 by reading
the pages below; **nothing was downloaded**.

What KI-3 and KI-2 need (`docs/known-issues.md`): physical boards actually hit by the LiDAR, standing
at **different distances, heights and tilts** (KITTI's are all at 5–8 m in nearly the same places on
every drive), **more than ~15 beams on each board**, and a published reference extrinsic obtained
**independently of plane fitting** — a reference produced by a plane-based target method cannot judge
`point_to_plane` without circularity — with an uncertainty well below the ~15 cm effect.

**Result: no public dataset found that meets the reference criterion. No download is proposed.**

| Candidate | Target scenes distributed? | Reference extrinsic, and how | Verdict |
|---|---|---|---|
| [Awesome-LiDAR-Camera-Calibration](https://github.com/Deephome/Awesome-LiDAR-Camera-Calibration) | — | — | **No dataset section at all**: papers and toolboxes only (target-based, targetless, other). Its target-based entries are algorithm repositories with no data and no stated reference uncertainty |
| [tier4/CalibrationTools](https://github.com/tier4/CalibrationTools) | no | none stated | Toolbox only (GPL-3.0); no recorded data |
| [PJLab-ADG/SensorsCalibration](https://github.com/PJLab-ADG/SensorsCalibration) (OpenCalib) | no | none stated | Board *patterns* (chessboard, circle, round-hole) and calibrators (Apache-2.0); no recorded data, no reference |
| [Hilti SLAM 2023](https://hilti-challenge.com/dataset-2023) | calibration sequences shipped (`calibration_handheld.bag`, `calibration_robot.zip`), **contents unverified** | not stated on the page; trajectory ground truth is a 3-DoF total-station track, which is not an extrinsic | **Only remaining lead.** PandarXT-32 (32 beams) + Alphasense/OAK-D. CC BY-NC-SA 3.0, 9–63 GB per bag. Check the file list before any download |
| [Hilti × Trimble SLAM 2026](https://hilti-trimble-challenge.com/dataset-2026) | no boards | — | **Excluded**: no LiDAR in the release (the XT32 served only the reference trajectory; its raw data is not included) |
| [FGSCalib](https://arxiv.org/abs/2611.30935) ([data](https://doi.org/10.5281/zenodo.24448317)) | targetless scenes | averaged from 43 manual calibrations (≈ 7.3 cm / 0.7° for a single one) | **Cannot test a target-based method**: no boards. Its reference is independent of plane fitting, so it could serve a targetless comparison later |
| arXiv [2611.23972](https://arxiv.org/abs/2611.23972) "Agreement Is Not Accuracy" | would fit: 600×840 mm checker plate, 128-channel units, 13 recordings | **CAD / mechanical drawing**, fixture RMS 0.11–0.17 mm, re-seating ≤ 1.7 mm | **Watch for release.** The paper says only that it *plans* to release code and data; no URL exists yet. The best reference of anything surveyed |
| KITTI raw (held) | yes, but all boards at 5–8 m | KITTI's own toolbox output | Already used; the reference is what KI-3 is measuring against. CC BY-NC-SA |
| Koide, `direct_visual_lidar_calibration` | targetless | — | Targetless, and a download was already refused once (2026-12-11) |

Next steps, in order, none of them a large download:

1. Read the Hilti 2023 calibration sequences' **file list** (e.g. on its Hugging Face mirror) to find out
   whether they contain boards at all, and what the provider says about how its extrinsics were obtained.
   32 beams is thin for "more than 15 per board" unless the boards are close.
2. Watch arXiv 2611.23972 for the promised release; its CAD reference with a stated mm uncertainty is the
   only surveyed reference good enough to judge a 15 cm effect.
3. Failing both, KI-3 needs **our own recording** (boards near and far, tilted, on the rig's own LiDAR), which
   is a hardware task and waits for the owner's authorisation.

Not resolved by any of this: the per-laser *elevation-angle* mechanism noted under KI-3. It is a literature
claim at millimetre scale, not evidence of ours, and testing it needs a plan amendment first.
