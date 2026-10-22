# LiDAR–camera (target-based) — evidence log

Data: KITTI raw `2011_09_26_drive_0119_extract` (calibration scene; CC BY-NC-SA, never in the
repository). Reference: `calib_velo_to_cam.txt` / `calib_cam_to_cam.txt` (KITTI toolbox output —
a reference comparison, not ground truth). Convention from the devkit readme: `(R|T)_velo_to_cam`
maps Velodyne points into **unrectified** cam0 coordinates; `R_rect_00` is a separate step that
does not apply to the unrectified `_extract` images.

## Feasibility analysis (offline, reference calibration used for analysis only)

- Velodyne scans projected onto cam0 frame 0 land on the boards and walls; ceiling boards get
  almost no returns.
- LiDAR-visible plane directions in cam0's view: left/right walls (parallel), front wall, floor
  and the two tilted boards on stands. Observability needs boards on at least three of these.
- OpenCV `findChessboardCornersSB` with exact sizes (largest first, masking found boards) finds
  6 of 13 boards on cam0 frame 0 (front wall + tilted stands) and two wrong sub-grids (PnP RMS
  18 px and 4.8 px). With those 6 boards the smallest singular value of the board normals is
  0.49 and a plane-to-plane solve was 14 cm off the reference in x — the side-wall boards are
  needed. Hence a multi-board detector.

## Multi-checkerboard detector (`checkerboard_set` target)

Re-implementation of the single-shot method of Geiger et al. (ICRA 2012): corner likelihood
from quadrant templates (radii 4/8/12 px), non-maximum suppression, edge orientations from a
gradient-orientation histogram, gradient least-squares sub-pixel position, correlation score,
and boards grown from 3×3 seeds by energy (−corners + corners·max collinearity error).

| image (frame 0) | boards | corners | time |
|---|---|---|---|
| cam0 (`image_00`) | 13 / 13 visible | 572 | 0.55 s |
| cam1, cam2, cam3 | 13 each | 568, 568, 559 | |

Including the strongly foreshortened side-wall boards and both ceiling boards.

Corner accuracy, per-board PnP reprojection RMS with KITTI's K_00/D_00 (same image):

| boards found by both | mscal set detector | SB exact size (ACCURACY) |
|---|---|---|
| 6 boards (front wall, stands) | 0.056 – 0.097 px | 0.040 – 0.094 px |
| the other 7 | 0.07 – 0.26 px | not found / wrong sub-grid |

SB is up to 0.03 px better where it works; an extra `cornerSubPix` pass on our corners did not
close the gap (0.056 → 0.074 px on one board), so it is not applied.

Unit test `CheckerboardSetFindsForeshortenedBoards`: four boards (5×7 frontal, 4×6 at ~60°,
6×4 at ~50°, 3×5 small) rendered 4× supersampled; all found with their full grids, corner RMS
< 0.15 px, worst < 0.4 px, each board a consistent grid (homography residual < 0.5 px).
Known limitation: small, strongly skewed boards (~8 px squares) can be missed, and detection is
not exactly mirror-symmetric (synthetic scene: 9 of 12 boards found, one tilted board found only
in the un-mirrored image).

## Algorithm `lidar_camera.target_planes` 1.0.0 (kind `lidar_camera`)

Static scene; inputs: Active camera intrinsics (bound), one camera stream, one LiDAR stream.
Result `T_cam_lidar` with p_cam = R p_lidar + t (direction of KITTI `calib_velo_to_cam`).

1. Camera: boards in the frame showing the most of them; PnP per board with the bound
   intrinsics → board plane, pose and inner-corner rectangle; boards with PnP RMS > 1 px dropped.
2. LiDAR: all scans merged (range ≤ 30 m, in front of the camera under the prior); 3 cm voxels
   for region-growing plane segmentation only.
3. Association under the coarse prior `initial_T_cam_lidar` (default: camera RDF from LiDAR FLU,
   t = 0; needs roughly 10° / 0.3 m): boards ↔ segments with compatible plane, nearby points;
   tolerances 15°/0.5 m → 3°/0.06 m; closed-form update (Kabsch on normals, regularised
   least squares for t) only from ≥ 3 non-degenerate pairs.
4. Point-to-plane Levenberg–Marquardt on the LiDAR points of each board. Board points are raw
   points (not voxel centroids), selected **in board coordinates**: near the camera plane and,
   projected orthogonally onto it, inside the inner-corner rectangle.

Validator `lidar_camera.plane_checks`: boards with points ≥ 3 (mandatory), normal diversity
≥ 0.1 (mandatory), point-to-plane RMS ≤ 3 cm, worst leave-one-board-out RMS ≤ 5 cm,
**distance scale** |1 − s| ≤ 2 % (7-parameter fit with a free scale on the camera's board
distances; points re-selected against the scaled planes from a 15 cm gate), **normal agreement**
≤ 2° (median over boards of the angle between a board's camera PnP normal and the normal of its
own LiDAR points) — all required; board coverage ≥ 0.5 (optional); translation std ≤ 2 cm
(advisory). Parameter uncertainties (translation std, per-board normal σ) are diagnostics only
and never decide Passed/Failed (requirements 4.12.13); an earlier normal-agreement check that
divided each angle by its estimated σ was replaced by the median angle for that reason.

Two selection biases were found with the synthetic test and removed: averaging noisy points in
3 cm voxels tilts local board normals by up to ~4° (voxel boundaries cut the noise asymmetrically),
and selecting points by the board's image hull correlates inclusion with each point's offset from
the plane (up to ~3° on a strongly tilted board). Selection in board coordinates on raw points
brought per-board LiDAR normals to 0.1–1.3° of the truth.

## Synthetic known answer (automated, `test_lidar_camera_e2e`)

Scene in `kitti_raw` layout: 12 boards (3 on a wall at 6 m, 7 free-standing at 3 m with tilts up
to ~45°, 2 small at 5.2 m), floor, LiDAR points on all surfaces with 1 cm isotropic noise, known
T (≈ 2° from the axis prior, t = (0.06, −0.08, −0.27) m). Intrinsics adopted from a separate
rendered single-board dataset at the same K.

| prior | boards with points | rotation error | translation error | RMS | scale | normal agreement | acceptance |
|---|---|---|---|---|---|---|---|
| default (axes, t = 0) | 9 / 9 detected | 0.21° | 1.06 cm | 10.0 mm | 1.0009 | 1.59σ | passed |
| perturbed (~4.5°, 0.2 m) | 9 / 9 | 0.21° | 1.06 cm | 10.0 mm | 1.0009 | 1.59σ | passed |

Guards: rotation < 0.3°, translation < 2 cm, |s − 1| < 0.5 %, acceptance passed, adopted and
formally exported (`lidar_camera.yaml`). Plane-math unit tests (`test_lidar_camera`): exact
recovery from plane pairs, point-to-plane from a 5°/0.2 m start, a 2 % distance scale recovered,
segmentation separating a free-standing board from wall and floor.

## KITTI 0119 (reference comparison, 2026-10-22) — validation Failed

Workspace: cam0 intrinsics from the 13 boards of one frame (`checkerboard_set`,
`estimate_k3=true`, see `camera_intrinsics.md`) adopted, then `lidar_camera` on the same drive
(32 scans merged). Run time 2.4 s.

| | value |
|---|---|
| boards detected / with LiDAR points | 13 / 10 (the two ceiling boards and one narrow side-wall board have < 30 points) |
| point-to-plane RMS | 21.0 mm |
| distance scale | 0.971 (**failed**, \|1 − s\| = 2.9 %) |
| normal agreement (median angle) | 3.28° (**failed**) |
| leave-one-board-out (worst) | 36 mm |
| **vs KITTI `calib_velo_to_cam`** | **3.7° / 13.9 cm** |
| acceptance validation | **Failed**: two required checks were evaluated and violated (Inconclusive would mean missing evidence) |

Per board, the camera and LiDAR normals agree to 0.5–1.2° for the near boards (3–4 m) but differ
by 3–9° for the distant front-wall boards (≈ 7.5 m) and 17° for one oblique side-wall board with
190 points. Diagnosis (offline, same corners and LiDAR points):

- The single-shot intrinsics determine the principal point poorly (≈ 35 px from KITTI's, which
  fits our corners equally well; `camera_intrinsics.md`). Recomputing the board planes with
  KITTI's K_00/D_00 instead moves the board normals by 0.9–12.6° (most for the small distant
  boards) and the distances by up to 3 %.
- With KITTI's intrinsics, a rigid fit lands 1.6° / 14 cm from KITTI's extrinsic, and a fit
  with a free distance scale 0.86° / 7 cm with s = 0.9865. Under KITTI's own intrinsics and
  extrinsic, every board's LiDAR points sit 2.5–10 cm in front of the camera-derived plane,
  growing with distance (~1.2 % of range): camera board distances (focal length × square size
  0.0995 m) and Velodyne ranges disagree in scale by about 1 % even for the reference.
- Earlier versions of this algorithm (image-hull selection, voxel points) gave 3.0° / 15 cm and
  4.8° / 19 cm on KITTI depending on the association path, with identical 22.3 mm RMS — the
  cost is flat in rotation here, so KITTI cannot rank such versions.

Conclusion: the algorithm is correct on synthetic data with a known answer; on KITTI the
agreement with the toolbox reference is limited by the single-shot intrinsics and a ~1 %
camera/LiDAR scale inconsistency, and the new checks reject that run. A clean KITTI extrinsic
comparison needs better intrinsics as input (e.g. importing KITTI's K_00 — not supported: a
result no algorithm produced would change the Run model; decision pending).

Future work: estimating the extrinsic from corner reprojection with each board constrained to
its LiDAR plane (per-board in-plane pose + extrinsic) would weight distant boards correctly; a
first prototype diverged because LiDAR board points were selected by image hull without a plane
gate (30–175 mm scatter).
