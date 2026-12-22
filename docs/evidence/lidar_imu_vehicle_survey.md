# LiDAR–IMU calibration on a ground vehicle: survey of open methods

2026-12-22. Read only: nothing was downloaded, built or run. Sources are the papers, READMEs and parts of the source code on the web.
Marked °: taken from an extracted summary of a page, not read word for word. Where the code and the paper differ, the code is given.
Used by [ADR-0009](../adr/0009-lidar-imu-on-a-vehicle.md) (proposed) and addendum 8 of [the plan](benchmark_plan.md).

Licences decide how a tool may be used here: GPL code and code without a licence are run separately, never copied into mscal.

## The methods

| Method | Motion it needs | What it assumes of a vehicle | Prior inputs | Directions the motion does not determine |
|---|---|---|---|---|
| **mscal now** (`lidar_imu` 1.x) | Turning about all three axes, 0.20 rad/s on the weakest | nothing | none | The validation fails the whole result; the run itself still writes a full transform |
| **LI-Init** ([paper](https://arxiv.org/abs/2202.11006), [code](https://github.com/hku-mars/LiDAR_IMU_Init)) | All three axes | nothing | none | Code: starts to calculate only when all three axes pass its threshold; no time limit found, so it seems to wait |
| **GRIL-Calib** ([paper](https://arxiv.org/abs/2312.14035), [code](https://github.com/Taeyoung96/GRIL-Calib)) | Driving; README: figure 8 on flat ground | Flat ground, seen by the LiDAR (Patchwork++) | **IMU height above the ground**; start values | Vertical lever arm comes from the two heights. All three axes must pass a lower, adjustable threshold (0.1 in the code). Nothing is marked as weak in the output |
| **licalib_tilted_ground** ([paper](https://arxiv.org/abs/2608.25135), [code](https://github.com/vkorotkine/licalib_tilted_ground)) | Driving, flat or tilted ground | Ground locally a plane (Patchwork++) | **IMU height**; start values near the truth; for tilted ground, gravity in the IMU frame from a flat recording | Vertical lever arm from the two heights; without that term it stayed at its start value (paper). Nothing is marked in the output, as far as read |
| **OA-LICalib** ([paper](https://arxiv.org/abs/2205.03276), [code](https://github.com/APRIL-ZJU/OA-LICalib)) | 10–20 s of full motion°; copes with less | nothing about the ground | Start values | Paper: updates only the directions that are determined (truncated SVD), the others keep their start value. **README: that part of the code is not released** |
| **LI-Calib** ([paper](https://arxiv.org/abs/2007.14759), [code](https://github.com/APRIL-ZJU/lidar_IMU_calib)) | not stated | nothing | none | Rotation start is refused below a fixed singular value (0.25) |
| **imu_lidar_calibration** ([paper](https://arxiv.org/abs/2104.12280), [code](https://github.com/unmannedlab/imu_lidar_calibration)) | At least two axes of rotation | nothing | IMU noise values | not handled. No time offset |
| **iKalibr** ([paper](https://arxiv.org/abs/2407.11420), [code](https://github.com/Unsigned-Long/iKalibr)) | Full motion | nothing | none found | not handled, as far as read |
| **FAST-LIO2**, extrinsic estimated online ([code](https://github.com/hku-mars/FAST_LIO)) | not stated | nothing | Start values | not stated; its README advises switching it off when the extrinsic is known |

Could not be read (the publisher returned nothing): "A Slope-Based Targetless Extrinsic Calibration Method for LiDAR-IMU Systems on
Ground Vehicles" (IEEE 11062849; its abstract, seen in a search result, says that driving on a slope helps the vertical lever arm), and
GCT-LICalib (2025), whose code is not public according to arXiv 2608.25135.

## Licence, and how each could be run here

| Method | Licence | Runs in | Remarks |
|---|---|---|---|
| GRIL-Calib | **Unclear**: no licence for the repository; it ships LI-Init's GPL-2.0 text; `package.xml` says BSD | its Dockerfile (ROS Noetic, no GPU found in it) | Listens live, so the bag has to be played, and two playbacks can differ. Velodyne point time: field `time` [s]; without it, times are guessed from the azimuth |
| licalib_tilted_ground | GPL-3.0 | its Docker files (ROS Melodic, no GPU asked for) | Reads the bag itself. Has scripts and settings for the sequences of the Zenodo record |
| OA-LICalib | GPL-3.0 | ROS Melodic | Nothing the tilted-ground fork does not have |
| LI-Init | GPL-2.0 | Docker | Expected to wait for ever on a vehicle |
| LI-Calib | GPL-3.0 | ROS 1 | VLP-16 only |
| imu_lidar_calibration | BSD-2-Clause | ROS Kinetic, Docker image | Ouster-128 only, as its README says |
| iKalibr | BSD-style text in the README | ROS | Not looked into further |

**Chosen for stage C: GRIL-Calib and licalib_tilted_ground.** They are the only two found whose released code treats the vehicle case.

## What the published numbers can and cannot say

- **There is no ground truth for the Zenodo data.** The Husky's reference is a tape measure and, for the rotation, looking at it. How the
  off-road vehicle was measured is not stated. The paper judges by the spread between sequences.
- **A small spread can mean "it stayed where it started".** In the paper's ablation the plain OA-LICalib had the lowest spread, because it
  hardly left the measured start value. The authors say so.
- **The vertical lever arm is put in, not found.** In the authors' Husky settings the LiDAR is 0.84201 m and the IMU 0.37846 m above the
  ground. The difference, 0.46355 m, is exactly the vertical start value (−0.46355 m, IMU z down).
- GRIL-Calib's own tables (M2DGR, HILTI, S3E) give 0.07–0.94° and 1.8–12.5 cm. They give no figure for the time offset.
- On the tilted Husky sequences the tilted-ground paper reports GRIL-Calib as diverging, with horizontal lever arms scattered by about a
  metre. GRIL-Calib asks for flat ground, so this is outside what it claims.

## What a vehicle's motion determines (calculation)

`scripts/bench/lidar_imu_vehicle_observability.py`: linear covariance over 120 s of **simulated** motion with white noise of the size seen in
`lidar_imu.md`. Scale errors, timing, vibration and drift are not in it. "None" means that it cannot be determined. The other
numbers hold for this assumed noise and grow with it; they do not promise that accuracy. One standard deviation, per axis:

| Motion (RMS) | Roll, pitch | Yaw | Lever arm, horizontal | Lever arm, vertical | Time offset |
|---|---|---|---|---|---|
| Flat, yaw 0.19 rad/s, speed changes 0.2 m/s² | 0.11° | 0.99° | 6.0 cm | **none** | 3.0 ms |
| Flat, yaw 0.5, speed changes 0.2 | 0.04° | 0.44° | 1.5 cm | **none** | 1.1 ms |
| Flat, yaw 0.5, speed changes 0.7 | 0.04° | 0.31° | 1.5 cm | **none** | 1.1 ms |
| Yaw 0.19, 0.2, and roll and pitch 0.05 rad/s at about 1 Hz | 0.10° | 0.27° | 2.0 cm | 2.5 cm | 0.8 ms |
| Yaw 0.5, 0.7, and roll and pitch 0.05 rad/s at about 1 Hz | 0.04° | 0.21° | 1.3 cm | 2.4 cm | 0.7 ms |
| Yaw 0.5, 0.7, a 10° ramp on and off every 40 s | 0.04° | 0.23° | 2.2 cm | 17 cm | 1.1 ms |
| All axes 0.5 rad/s (carried by hand) | 0.03° | 0.03° | 0.2 cm | 0.2 cm | 0.1 ms |

Two halves of a drive differ by about twice these numbers (each half has √2 times the deviation, and two are compared). The same for
longer drives, as the difference to expect between halves (lever arm: length in the plane):

| Motion | Yaw, 120 / 240 / 480 s | Horizontal lever arm, 120 / 240 / 480 s |
|---|---|---|
| Flat, yaw 0.19 rad/s, speed changes 0.2 m/s² | 2.0 / 1.4 / 1.0° | 17 / 12 / 9 cm |
| Flat, yaw 0.5, speed changes 0.7 | 0.6 / 0.4 / 0.3° | 4.3 / 3.0 / 2.1 cm |
| Yaw 0.19, 0.2, roll and pitch 0.05 rad/s | 0.5 / 0.4 / 0.3° | 5.5 / 3.9 / 2.8 cm |
| Yaw 0.5, 0.7, roll and pitch 0.05 rad/s | 0.4 / 0.3 / 0.2° | 3.5 / 2.4 / 1.7 cm |

Reading:
- On flat ground nothing in the motion shows the vertical lever arm, however long the drive. The accelerometer's vertical bias and the size
  of gravity cannot be told apart either; fixing the size of gravity cures that, not the lever arm.
- Turning faster helps the horizontal lever arm most, changing speed helps the yaw angle.
- A slow ramp adds little to the vertical lever arm. Quick rolling and pitching adds much more, as far as the LiDAR odometry can follow it
  faithfully, which this calculation takes for granted.
