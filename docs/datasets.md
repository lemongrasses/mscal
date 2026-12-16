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
