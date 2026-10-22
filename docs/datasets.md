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
