# Calibration interchange: import and export formats

mscal reads calibrations made elsewhere (vendor, another tool, an earlier system) as **external
parameter sets**: kept with their source and frames, usable as task inputs, never adopted. It writes
adopted (or diagnostic) results in the same formats, so a result exported by mscal imports back with the
same values. Implementation: `src/engine/src/param_formats.cpp` (import), `src/engine/src/export.cpp`
(export); tests: `tests/unit/test_interchange.cpp`.

## Formats

| Format | Kind | Import | Export file | Notes |
|---|---|---|---|---|
| `mscal_json` | any | yes | `calibration.json` | lossless: the whole result with provenance, state and caution |

`calibration.json` schema `mscal.calibration_export.v3` (2026-11-04; v1 and v2 files are still read):
`status` is `formal` (Active, validated, no open validity reasons), `candidate` (the same for a kind whose
accuracy is not formally accepted: LiDAR–camera, LiDAR–IMU, or whose method the exporting version does not
have, or computed with a camera calibration that is itself not accepted; for research and comparison, never `formal`;
v2 called it `formal_checks_only`) or `diagnostic`; `accuracy_acceptance`
(`{"status": "not_accepted", "result_class": "candidate", "reasons", "basis"}`) for those kinds;
`validation.quality` for IMU noise (white noise and random walk assessed separately);
`validation.area_of_use` for camera intrinsics (validator 1.2: the radius the validation covers, declared
or the valid image radius; the YAML exports carry it as a trailing comment). An import keeps the caution
and the accuracy acceptance with the parameter set, and a result computed with that set is a candidate too.
The YAML files of a candidate carry a comment line `# CANDIDATE RESULT - ...`. When a result used an imported
camera calibration that says nothing of its accuracy, its YAML files and the report say in one line that the calibration
comes from outside the workspace; the KITTI text files and `calibration.json` do not have that line, the latter names the
parameter set and its source. An import of a YAML file does not read these comments.
| `kalibr_camchain` | camera_intrinsics | yes (`--select cam0`) | `camchain.yaml` | pinhole + radtan (4 coefficients) or equidistant |
| `kalibr_camchain` | camera_imu | yes | `camchain-imucam.yaml` | `T_cam_imu`, `timeshift_cam_imu`, with the intrinsics the run used; trailing comments say within which radius they were used (camera_imu ≥ 1.2) and which clocks the time shift is between (≥ 1.4) |
| `kalibr_imu` | imu_noise | yes (top level or `imu0`) | `imu.yaml` | noise densities, random walks, `update_rate` |
| `opencv_yaml` | camera_intrinsics | yes | `opencv_camera.yaml` | `cv::FileStorage` K / D (or `camera_matrix` / `distortion_coefficients`) |
| `ros_camera_info` | camera_intrinsics | yes | `camera_info.yaml` | ROS `camera_calibration` (ost.yaml): `plumb_bob` or `equidistant` |
| `kitti_cam_to_cam` | camera_intrinsics | yes (`--select 00`) | — | KITTI raw `calib_cam_to_cam.txt`, unrectified K / D |
| `kitti_velo_to_cam` | lidar_camera | yes | `calib_velo_to_cam.txt` | KITTI raw R / T |
| `kitti_imu_to_velo` | lidar_imu | yes | `calib_imu_to_velo.txt` | KITTI raw R / T |
| `dso_camera` | camera_intrinsics | yes | — | DSO `camera.txt` (line 1 `RadTan` / `EquiDistant` / `Pinhole`, or DSO's unprefixed 8 / 5 numbers; line 2 the input size). Relative form (cx < 1 and cy < 1, as DSO decides) converted as DSO does: fx·W, fy·H, cx·W − 0.5, cy·H − 0.5. Lines 3–4 (DSO's rectified output) are not read. `FOV` and `KannalaBrandt` refused |
| `ros_tf_static` | camera_imu, lidar_camera, lidar_imu | yes (`--select camera=<frame>,imu=<frame>`) | — | static transforms taken from a bag (below); the frames must be named; no time offset |
| `auto` | | yes | | recognised from the content; the two KITTI R / T files by the kind asked for |

The mscal-only files `camera_imu.yaml`, `lidar_camera.yaml` and `lidar_imu.yaml` are still written for
reading by people; they are not import formats (use the standard ones above).

## Conventions

| Quantity | Convention | Unit |
|---|---|---|
| `T_cam_imu` | p_cam = T_cam_imu · p_imu (Kalibr "imu0 to cam0") | m |
| `timeshift_cam_imu_s` | t_imu = t_cam + shift (Kalibr) | s |
| `T_cam_lidar` | p_cam = R · p_lidar + T (KITTI `calib_velo_to_cam`) | m |
| `T_lidar_imu` | p_lidar = R · p_imu + T (KITTI `calib_imu_to_velo`); `T_imu_lidar` is its inverse | m |
| `timeshift_lidar_imu_s` | t_imu = t_lidar + shift | s |
| intrinsics | fx, fy, cx, cy of the distorted (raw) image; radtan k1 k2 p1 p2 [k3]; equidistant k1..k4 (OpenCV fisheye = Kalibr equidistant) | px |
| IMU noise | densities: rad/s/√Hz, m/s²/√Hz; random walks: rad/s²/√Hz, m/s³/√Hz | |

None of the formats is rescaled on import or export (DSO's relative form is DSO's own definition, converted
as DSO converts it). Rotations must be proper rotations: a reflection (determinant −1, a left-handed frame) is
refused.

Values are checked after parsing (`algorithms::check_result_values`), whatever the format; a file that looks like
another unit is **refused rather than guessed**:

| Refused | Taken for |
|---|---|
| any number not finite (YAML `.nan`, `.inf`) | a broken file |
| focal length below 10 px | normalised intrinsics (relative to the image size) |
| principal point outside the image | intrinsics of another resolution, or relative values |
| sensor-to-sensor translation longer than 10 m | millimetres |
| `timeshift_cam_imu` beyond ±1 s | milliseconds |
| truncated, wrong-sized or unparsable entries | (named in the message) |

An external parameter set is never a validated input, even an mscal `calibration.json` that carries
`validation.area_of_use`: as an input of camera–IMU or LiDAR–camera its area source is `none` (or `declared`),
and their validation stays Inconclusive (`tests/unit/test_camera_imu_area.cpp`,
`AnMscalExportReimportedAsExternalIsNotAValidatedArea`). To use a calibration formally, calibrate and validate it
in mscal.

Not read today: Kalibr multi-camera chains beyond one camera per import (the rig has one camera).

## From a bag: CameraInfo and /tf_static (optional, offline)

For comparison with what a rig was configured with. ROS is not needed (`rosbags`); ROS 1 `.bag` and rosbag2 are read:

```
python3 -I scripts/convert/rosbag_params.py --pkgs <rosbags dir> --bag <bag> --out <dir> \
    --camera-info /basler/camera_info=cam0 --tf-static
mscal params import <dir>/cam0_camera_info.yaml --kind camera_intrinsics --sensor <camera> --source-type prior_system
mscal params import <dir>/tf_static.yaml --kind camera_imu --sensor <camera> --sensor <imu> \
    --select camera=<optical frame>,imu=<imu frame> --source-type prior_system
```

- What a bag states is how the rig was **configured**, not a calibration mscal checked: an external parameter set,
  with the rule above (Inconclusive when used as an input; not adoptable).
- Frames are named by the user. The camera's is its **optical** frame (z forward, x right), normally CameraInfo's
  `header.frame_id`, which the file and the parameter set keep. A camera body frame is 90° off, and nothing in the
  data can tell; the parameter set says it was not checked.
- A static transform states no time offset. It is recorded as unknown, not as 0.
- Refused, not guessed: an uncalibrated CameraInfo (K = 0), binning, a region of interest, CameraInfo that changes
  within the bag, other distortion models, skew; quaternions that are not unit length, a frame with two parents, an
  edge stated twice with different values, loops, frames that are not connected.
- The rig's recorder writes neither topic today (`docs/timing.md`).

Tests: `tests/e2e/test_rosbag_params.py` (synthetic bags), `Interchange.RosStaticTransformsNeedExplicitFrames`. Real
data (reference comparison, 2026-12-15), the Hilti 2021 UZH run 2 bag (ROS 1, 15 static transforms) against the
provider's `calibration.yaml`: the five cameras, three IMUs and two LiDARs agree (below 0.0001° and 1 µm); `prism` and
`pole_tip` have other parents there and agree once the chain is composed; `optitrack_marker` does **not** agree (83°,
320 mm), an inconsistency of the published files.

## What does not travel

| Case | Why | What to use |
|---|---|---|
| radtan with k3 in Kalibr | Kalibr radtan has 4 coefficients | `opencv_camera.yaml`, `camera_info.yaml` (plumb_bob, 5), `calibration.json` |
| LiDAR–IMU time offset in KITTI files | the KITTI file has no time field | `calibration.json` (or `lidar_imu.yaml` to read) |
| camera–IMU intrinsics with k3 in `camchain-imucam.yaml` | Kalibr radtan has 4 coefficients | the file is written without the intrinsics block; export the intrinsics separately |
| ROS `rational_polynomial`, Kalibr `omni` / `ds` / `fov` models | not supported by mscal's camera models | refused with the model's name |
| Kalibr multi-camera chains | one camera per import (`--select camN`); `T_cn_cnm1` is not read | import each camera |
| rectification / projection (KITTI `R_rect`, `P_rect`; ROS `R`, `P`) | describe rectified images | not part of a camera_intrinsics set |

## Round trip (tests)

`test_interchange` (synthetic, every commit): for every kind, an adopted result is exported and every
exported file is imported again, with its format and with `auto`: intrinsics (radtan, radtan + k3,
equidistant) through JSON, Kalibr, OpenCV and ROS files; camera–IMU through JSON and camchain-imucam
(transform, direction checked by mapping a point, time-shift sign, and the intrinsics block); LiDAR–camera
and LiDAR–IMU through JSON and the KITTI files; IMU noise through JSON and Kalibr `imu.yaml`. Values agree
to 1e-12 (doubles are written with 17 significant digits). With `MSCAL_DATASETS`, reference files from
other tools import with their published values: TUM-VI Kalibr camchain-imucam and imu YAML, KITTI raw
2011_09_26 `calib_imu_to_velo.txt` and `calib_velo_to_cam.txt` (reference comparison).

## Use

```
mscal params import camchain-imucam.yaml --kind camera_imu --sensor cam0 --sensor imu0 \
      --source-type prior_system --description "Kalibr run 2024-05"      # --format auto (default)
mscal params list
```

GUI: Sensors & datasets → Import parameters… (format `auto` by default). An imported set can be chosen as a
task input instead of the adopted result (e.g. vendor intrinsics for a camera–IMU task).
