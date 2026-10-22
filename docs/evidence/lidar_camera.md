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
