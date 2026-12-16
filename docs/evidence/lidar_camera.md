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

## Algorithm `lidar_camera.target_planes` 1.3.0 (kind `lidar_camera`)

1.4.0 (2026-12-11, `benchmark_plan.md` addendum 5): boards are posed only from corners within the validated area
of use of the intrinsics (Required `intrinsics_area_of_use` in validator 1.4); evidence in
`docs/evidence/validation_cycle3.md`.

1.5.0 (2026-12-16): the KI-2 translation sensitivity of the board layout is recorded
(`translation_gain`, `translation_gain_dt_y`, `translation_gain_condition`, `translation_gain_boards`), and
validator 1.5 reports it as an Advisory row `translation_sensitivity`. Nothing else changed: no estimate, no
check and no threshold. See the KI-2 section below.

Static scene; inputs: camera intrinsics (the Active result, or an external parameter set named by
the task), one camera stream, one LiDAR stream.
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
   projected orthogonally onto it, inside the inner-corner rectangle. Every board weighs the same
   (`board_weighting = equal`, default).
5. `fit_scale` (default since 1.1.0): the final fit has a free camera/LiDAR distance scale s
   (n·(R p + t) + s·d = 0), so a target-size, focal-length or LiDAR range-scale error does not bias
   R and t; s is reported in the result (`distance_scale_applied`) and still checked.
6. `rotation_from` (1.2.0): `point_to_plane` (default) solves R and t together as above;
   `board_normals` takes R from each board's trimmed LiDAR plane normal against its camera normal
   (Kabsch, boards equally) and then t [and s] in closed form with R fixed. Comparison below.

Validator `lidar_camera.plane_checks`: boards with points ≥ 3 (mandatory), normal diversity
≥ 0.1 (mandatory), point-to-plane RMS ≤ 3 cm, worst leave-one-board-out RMS ≤ 5 cm,
**distance scale** |1 − s| ≤ 2 % (7-parameter fit with a free scale on the camera's board
distances; points re-selected against the scaled planes from a 15 cm gate), **normal agreement**
≤ 2° (median over boards of the angle between a board's camera PnP normal and the normal of its
own LiDAR points; **held out** since 1.2.0: each board's LiDAR normal is rotated by the extrinsic
solved without that board, fewer than 3 such boards → not evaluated → Inconclusive) — all required; board coverage ≥ 0.5 (optional); translation std ≤ 2 cm
(advisory); **board outline** ≤ 3 cm (advisory, 1.3.0: median in-plane offset of free-standing
boards' LiDAR extent from their corner grid; below). Parameter uncertainties (translation std, per-board normal σ) are diagnostics only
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
| default (axes, t = 0) | 9 / 9 detected | 0.16° | 0.58 cm | 10.0 mm | 1.0013 | 0.73° | passed |
| perturbed (~4.5°, 0.2 m) | 9 / 9 | 0.16° | 0.58 cm | 10.0 mm | 1.0013 | 0.73° | passed |

(1.0.0, rigid model, point weighting: 0.21° / 1.06 cm.) LiDAR ranges 1.4 % too long (a range-scale
error of the size seen on KITTI): the rigid model is off by 1.80° / 12.2 cm, the free-scale fit by
0.13° / 0.69 cm with s = 1.0157 (true 1.014) — `FreeScaleFitAbsorbsRangeScaleError`.
External intrinsics (KITTI `calib_cam_to_cam` format) bound instead of the Active result give the
same answer, recorded as an external input with its source in the run and the export
(`ExternalIntrinsicsInput`).

Guards: rotation < 0.3°, translation < 2 cm, |s − 1| < 0.5 %, acceptance passed, adopted and
formally exported (`lidar_camera.yaml`). Plane-math unit tests (`test_lidar_camera`): exact
recovery from plane pairs, point-to-plane from a 5°/0.2 m start, a 2 % distance scale recovered,
segmentation separating a free-standing board from wall and floor.

## KITTI 0119 (reference comparison, 2026-10-22, algorithm 1.1.0) — validation Failed

Question: does the disagreement with KITTI's `calib_velo_to_cam` come from the intrinsics or from
the extrinsic algorithm? KITTI's K_00/D_00 were imported as an external parameter set
(`mscal params import … --format kitti_cam_to_cam --source-type reference_dataset`) and bound as
the intrinsics input; KITTI's `calib_velo_to_cam` was imported the same way for comparison.
Same drive, 32 scans merged, run time ≈ 2.5 s.

| intrinsics | model | vs KITTI `calib_velo_to_cam` | distance scale | normal agreement (median) | validation |
|---|---|---|---|---|---|
| mscal single shot (13 boards) | rigid (1.0.0) | 3.7° / 13.9 cm | 0.971 | 3.28° | Failed (scale, normals) |
| mscal single shot | free scale, equal boards (1.1.0) | 3.0° / 14.8 cm | 0.971 | 3.33° | Failed (scale, normals) |
| **KITTI K_00 (external)** | rigid, point weighting | 1.03° / 13.8 cm | 0.986 | 2.47° | Failed (normals, leave-one-out 54.6 mm) |
| **KITTI K_00 (external)** | **free scale, equal boards (1.1.0)** | **0.79° / 6.6 cm** | 0.987 | 2.64° | **Failed** (normals only) |
| KITTI K_00 + KITTI's own extrinsic | (offline statistic) | — | — | 1.33° | — |

"Failed" throughout: required checks were evaluated and violated. Inconclusive would mean that
required evidence is missing, which is not the case.

Findings:

- **Rotation error: mostly the intrinsics.** With KITTI's intrinsics the rotation difference
  drops from 3.0–3.7° to about 0.8°. Single-shot intrinsics leave the principal point weakly
  determined (≈ 35 px from KITTI's) and tilt the PnP normals of small distant boards
  (0.9–12.6° between the two intrinsics sets, same corners).
- **Translation error: a camera/LiDAR scale mismatch, not the intrinsics.** With KITTI's
  intrinsics the rigid fit is still 13.8 cm off. Camera board distances (focal length × square
  size 0.0995 m) are 1.4 % longer than the Velodyne ranges; even under KITTI's own calibration
  every board's LiDAR points sit 2.5–10 cm in front of the camera plane, growing with range. A
  rigid fit absorbs this by shifting t (the synthetic 1.4 % case reproduces a 12 cm bias).
  Fitting a free scale halves the difference (6.6 cm), the remaining part being vertical.
- **Vertical translation is weakly constrained in this scene.** Only the two tilted stand boards
  have normals with a large vertical component (the ceiling boards get < 8 LiDAR points), and on
  both the camera and LiDAR normals disagree by about 5° under KITTI's own calibration as well —
  a property of the data (board/stand geometry or Velodyne per-laser range offsets), not of the
  solver.
- Equal board weighting vs point weighting changes little (0.79° / 6.6 cm vs 0.76° / 6.9 cm).
- The run fails `normal_agreement` (median 2.64° > 2°). Under KITTI's own extrinsic the same
  statistic is 1.33°: our extrinsic matches board distances better (free scale), KITTI's matches
  board orientations better; this data cannot say which is closer to the truth (KITTI's
  calibration is a toolbox output from stereo, not ground truth).

Single-shot intrinsics run (mscal intrinsics adopted from the same frame): 10–11 boards with
LiDAR points (the two ceiling boards and one narrow side-wall board have < 30), point-to-plane RMS
≈ 21 mm.

Possible next steps (not done): a cost that also weights the board orientations seen by the
camera (e.g. corner reprojection with each board constrained to its LiDAR plane; a first
prototype diverged because LiDAR board points were selected by image hull without a plane gate);
datasets with more vertical-normal boards (ceiling coverage) for a vertical-translation check.

## `rotation_from`: point_to_plane vs board_normals (algorithm 1.2.0, 2026-10-22)

Owner's choice (option A): add board-normal alignment and compare before/after, without tuning to
one dataset; if vertical translation stays off, add KITTI scenes.

**Synthetic (known truth, `RotationSourcesCompared`).** Exact renderer K bound as an external
parameter set, two noise seeds × three scenes (dense 1 cm noise; dense with LiDAR ranges ×1.014;
KITTI-like 64-beam ring scan, +2…−24.8° elevation, 2 cm range noise). Worst case:
point_to_plane 0.23° / 1.7 cm, board_normals 0.50° / 5.1 cm (x86, OpenCV 4.5.4; the guards also
pass on ARM64 / NVIDIA OpenCV 4.8.0 in CI). With intrinsics *calibrated* from rendered images
instead, the ranking was platform dependent (x86/OpenCV 4.5.4: 0.16° vs 0.56°; ARM64/OpenCV 4.8.0:
0.24° vs 0.13° on the dense scene): intrinsics error dominated, so that comparison is not used.

**KITTI, all five raw calibration drives (reference-tool comparison; `scripts/kitti/lidar_camera_drives.py`).** Each date's K_00/D_00
imported as an external parameter set; errors against that date's `calib_velo_to_cam` (KITTI
toolbox output, not ground truth). Free scale, equal boards. Prior: axes with
t = (0, −0.08, −0.27) m (rounded from a mount; the default t = 0 fails on 2011_09_30, where the
LiDAR is 33 cm behind the camera — beyond the documented ~0.3 m prior tolerance: the associated
boards were too similar in normal for the closed-form update, "only 1 board has LiDAR points").

| drive | point_to_plane: rot / \|dt\| (dt y) | validation | board_normals: rot / \|dt\| (dt y) | validation |
|---|---|---|---|---|
| 2011_09_26_0119 | 0.72° / 5.9 cm (−5.4) | Failed (normals 3.43°) | 1.97° / 16.8 cm (+16.6) | Failed (normals) |
| 2011_09_28_0225 | 2.27° / 21.2 cm (−19.8) | Failed (normals 2.10°) | 0.75° / 9.4 cm (−7.2) | Passed |
| 2011_09_29_0108 | 1.57° / 14.9 cm (−14.8) | **Passed** | 0.80° / 7.5 cm (−6.6) | Passed |
| 2011_09_30_0072 | 2.34° / 24.4 cm (−22.3) | **Passed** | 1.43° / 15.9 cm (−11.6) | Failed (normals, LOBO) |
| 2011_10_03_0058 | 1.67° / 16.7 cm (−16.2) | Failed (LOBO 50.8 mm) | 0.86° / 5.3 cm (+3.3) | Failed (normals, LOBO) |
| **mean** | **1.72° / 16.6 cm, dt y −15.7** | | **1.16° / 11.0 cm, dt y −1.1** | |

(With the default prior the four drives that run give the same errors within 0.1°/1 cm, but
point_to_plane on 0058 then *passes* — leave-one-board-out 50.8 mm vs 5 cm flips with the prior at
the same error. Rigid model, point_to_plane, default prior: mean 1.67° / 14.3 cm over four drives.)

Findings:

- Drive 0119 alone was misleading: it is the one drive where point_to_plane is closer to the
  reference. Over five drives point_to_plane shows a **systematic vertical offset** (−5 to −22 cm)
  that board_normals does not.
- On synthetic data (isotropic noise, no beam structure errors) point_to_plane is the more
  accurate method. The KITTI disagreement therefore points at something systematic in real
  Velodyne returns on the boards (e.g. per-laser range/elevation offsets) that couples into
  translation through the point-to-plane cost — not shown yet.
- KITTI's reference comes from a checkerboard toolbox that may itself rely on plane-normal
  alignment, so agreement with it is not independent evidence for board_normals.
- **Default unchanged (point_to_plane)** until independent evidence decides: a board-outline check
  (LiDAR board extent vs the detected corner grid in board coordinates, which does not use plane
  distances; `scripts/kitti/board_outline.py`) was written but its run was stopped by the host for
  low memory; not yet re-run.
- **Validation does not bound translation error on real data:** point_to_plane passes drives that
  are 15–24 cm from the reference (0108 and 0072 with the mount prior; 0108 and 0058 with the
  default prior), and outcomes flip between drives and with the prior for both methods. See
  `docs/known-issues.md` KI-2.

## Initial guess and board outline (algorithm 1.3.0, 2026-10-22)

(The prior-sensitivity runs used 1.2.0 and 1.3.0 binaries — the build changed while they ran; the solver
is the same in both, 1.3.0 only adds the Advisory outline check, so errors and outcomes are comparable.)

One drive per process (`scripts/kitti/prior_sensitivity.py`, `board_outline.py`,
`displacement.py`; the outline check peaks at ~200–270 MB — its first version allocated an N×N
SVD matrix, which is what exhausted memory). Reference-tool comparison throughout.

**Initial guess.** Six priors per drive, both methods: axes with t = 0 (default), a rough mount
prior t = (0, −0.08, −0.27) m, and four perturbations of it (4° about x/y/z or a diagonal plus
0.1–0.15 m).

| drive | same solution (within ~0.1° / 0.5 cm) | different solution → validation | no result |
|---|---|---|---|
| 0119 | all 6 | — | — |
| 0225 | default, mount, p2, p3 | p4: 27° / 16° off → **Failed** (both methods) | p1 (free-scale fit failed) |
| 0108 | default, mount, p2, p3, p4 | p1: 3.4° / 3.8° off → **Failed** (both) | — |
| 0072 | mount, p3, p4 | p1: point_to_plane 4.9° off → **Failed**; board_normals 1.0° → Passed | default, p2 (0–1 boards with points) |
| 0058 | all 6 | — | — |

A bad initial guess either fails the run or lands on a solution that validation fails; in these
30 cases it never produced a wrong solution that passed. The default prior (t = 0) is too far on
2011_09_30 (LiDAR 33 cm behind the camera).

**Board outline (Advisory check `board_outline`).** Synthetic scene (equal borders): 5.9 mm over 6
boards at the true extrinsic (guard < 2 cm); unit test: a 4 cm in-plane shift is measured as
4 cm, a board flush with a wall is not outlined. On KITTI only 1–2 boards per drive are free
standing (the two stands), and the reference itself gives +2.3…+3.2 cm vertical (+5.2 cm
horizontal on 0058) — board borders are not equal, or edge returns bias the extent. Differences
between candidates are ≤ ~3 cm although they disagree with the reference by 7–20 cm vertically;
gross failures do show (0072 p1 point_to_plane: +9.6 cm). It stays Advisory.

**Why the scenes cannot decide (displacement).** All boards of every drive are 4.9–7.8 m from
the camera. For the same LiDAR point, point_to_plane and KITTI's reference differ by a median
2–10 cm at the boards but 17–60 cm at 20 m (board_normals: 2.5–7 cm at the boards, 16–53 cm at
20 m): rotation and translation trade off about the board depth, and boards at one depth do not
constrain the trade. The "15 cm vertical error" is mostly this trade; which candidate is right
cannot be decided from these scenes, and none of the checks (outline included) can see it.
Consequence for capture: boards at clearly different distances (e.g. ~2 m and ≥ 10 m) are
needed for an extrinsic that holds at other ranges. The run now records
`board_distance_range_m`.

## KI-3: source of the vertical offset on KITTI (reference comparison, 2026-12-15)

Plan, criteria and amendments: `benchmark_plan.md` addendum 7, 7a–7c. Script: `scripts/kitti/ki3_analysis.py`. No
algorithm change. The offline port of the 1.4 solver reproduces `mscal run` on all ten cases (5 drives × 2 methods) within
0.03° and 0.12 cm. "Gap" = mean dt y of board_normals minus point_to_plane, 14.6 cm.

**Result: point_to_plane, not KITTI's reference, is the one that is off at the boards. The source was not found.** The
first part rests on H8 alone, a test added after H1–H7 were seen, with margins of 1.3–1.6 cm against a limit of 1 cm.

| # | Hypothesis | Measured | Reading by the plan |
|---|---|---|---|
| H1 | Millimetre errors amplified by weak geometry | 15 cm of dt y needs 31–37 mm of misfit on every board; weakest direction: pitch with height on all drives; the two methods differ along it (cosine ≥ 0.9) on 3 of 5 | **excluded**: centimetres are needed, not millimetres |
| H2 | Solver bias | ideal points, 2 cm noise: point_to_plane ≤ 0.24 cm; board_normals +0.8…+3.1 cm, always positive | point_to_plane **excluded**; board_normals has a small bias, undecided |
| H3 | Range offset per laser | 17.7 mm standard deviation, correlated over all 10 drive pairs (0.53–0.88) | criterion met, but **not separable from the board's place**: each board is hit by the same lasers every day, so a board's own error would correlate too. Third version of the estimator, the first to pass its known-answer check |
| H3x | Removing those offsets closes the gap | point_to_plane moves −0.6 cm; board_normals −1.1 → −14.3 cm | **excluded** for this estimate, which cannot see a trend over the lasers of one board; H8 gets worse for board_normals with it on 4 of 5 drives |
| H4 | One laser block | the 3–4 boards hit by both blocks fix no pose; per block with all boards, the lower block alone often has no solution | **not answered** |
| H5 | Constant elevation error, ±0.205° | moves dt y by 0.1 cm | **excluded** (so its origin in published code was not looked up) |
| H6 | Black and white squares | bright returns measure 1–26 mm longer on 52 of 53 boards; using one class only moves point_to_plane by +0.7 / −0.9 cm | **real, but not the source** |
| H7 | Camera side | tilt between camera and LiDAR normals per board is the same in all four cameras (correlation 0.96–1.00); dt y of point_to_plane still differs by up to 12 cm between cameras on one drive (0225: −19.8 / −17.9 / −7.9 / −18.2) | **excluded as the source of the tilts**; the difference between cameras is unexplained |
| H8 | The reference is off (added after H1–H7) | checkerboard pattern, no plane distances: median vertical misplacement 0.7–1.3 cm with the reference, 2.1–2.6 cm with point_to_plane | reference better by > 1 cm on **5 of 5** drives |
| H9 | Laser offsets tilt boards that few lasers hit (post-hoc) | predicted from other drives *and* other board places: correlation 0.79, RMS tilt 3.7 → 2.7°, criteria met on 2 of 5 drives | **undecided = no finding** |

Notes:
- H8's known answer (0 and 4 cm imposed) was found within 0.02 cm on every drive. It tests the board depth (5–8 m) only.
  It does not rank board_normals against point_to_plane clearly (better by > 1 cm on 2 drives, worse on 1), so the
  default method stays.
- H9's first control failed (one of five made-up cases missed). The rule was then loosened, before the real result was
  computed, to "only *supported* counts" (7c). On 20 new draws each it detects 14 of 20 made-up laser offsets and raises
  0 of 20 false alarms. Its correction does not improve the H8 measure for point_to_plane on any drive by 1 cm.
- Independent made-up laser offsets of 15 mm scatter dt y by 2.2–2.7 cm for point_to_plane and 6–9 cm for
  board_normals (post-hoc). So they can explain why board_normals varies from drive to drive, not a 16 cm
  offset of one sign in point_to_plane.
- The boards stand in nearly the same places on all five drives, so five drives are much less than five independent
  scenes. What is tied to a place cannot be separated from what is tied to a laser here.
- KITTI's laser index is recoverable: each text file lists the 64 lasers one after the other, each starting where the
  azimuth passes from − to +. The last one or two scans of a drive are incomplete and have no reliable index.

What would decide it: boards in different places and tilts per scene, hit by more than 15 lasers each, or a LiDAR whose
per-laser calibration is available.

## KI-2: can the board layout tell when to trust the translation? (synthetic known answer, 2026-12-15)

`scripts/kitti/ki2_layouts.py`, as fixed in addendum 7: 200 synthetic layouts, threshold chosen on one half and judged on the
other; usable when at most 10 % are wrong on each side. Without injected errors the pose is recovered exactly. The
gain for the whole translation was added to the planned metrics. Injected errors at their planned size, two sets of
layouts (seeds 2026 / 7):

| Metric | Rank correlation with the translation error | Good layouts flagged | Bad layouts let through |
|---|---|---|---|
| Farthest / nearest board | +0.14 / −0.03 | 47 / 57 % | 58 / 57 % |
| Spread of distances / mean | 0.00 / −0.13 | 56 / 57 % | 58 / 57 % |
| Gain of dt y | +0.59 / +0.59 | 33 / 25 % | 29 / 26 % |
| Gain of the translation (added) | +0.85 / +0.82 | 20 / 21 % | 18 / 0 % |

**No metric is usable**, at half and at twice the errors either. By the plan KITTI was therefore not judged with any.

- **The check proposed until now, the spread of board distances, carries almost no information about the translation**
  when boards also differ in tilt and direction. For the error at 20 m the distance ratio helps weakly (rank correlation 0.10–0.35).
- The gain, which uses normals, places and distances together, ranks layouts well but does not give a pass/fail line at
  10 %. It could inform the user as an Advisory figure; that is a proposal for the owner, not implemented. It is
  a linearised parameter sensitivity, so anything beyond Advisory would touch rule 4.12.13.
- The error model (5 mm offset, 0.3° tilt, 1 % scale, 2 cm noise, independent per board) is an assumption. KITTI's boards
  show tilts of several degrees (H7), far beyond it, so these figures say nothing about accuracy on KITTI.

### The gain as an Advisory indicator (algorithm / validator 1.5, 2026-12-16)

Owner decision of 2026-12-16: report the gain, do not judge with it. Implemented exactly as
measured above, with no threshold anywhere.

- **What it is.** `translation_gain(groups, R)` in `src/algorithms/src/lidar_camera/planes.cpp`:
  the 7-parameter (rotation, translation, distance scale) normal matrix H at the solved rotation,
  every board averaged over its own points; the gain of board *k* is `pinv(H)` times that board's
  mean Jacobian row, and the reported figure is the translation part added in quadrature over the
  boards. Dimensionless, so cm per cm is the same number as m per m.
- **What it says.** If every board's plane distance were independently wrong by 1 cm, the fitted
  translation would move by *X* cm. It is a property of the layout's geometry, not a measurement of
  the run's error, and KI-2 found no usable pass/fail line for it (20 / 18 % wrong at the 10 % rule).
  The `reason` text says so in those words on every surface.
- **Where it is shown.** One Advisory row with **no comparator and no threshold**, rendered as
  `information` (`model::is_information` / `status_text`): CLI `validate` and `history`, the GUI
  validations and acceptance pages, the result viewer and the HTML report. Advisory checks never
  decide (`compute_outcome`), and a row with no condition raises an *information* hint, not a
  warning (`src/engine/src/evidence.cpp`). Requirement 4.12.13 is therefore met, as for
  `translation_std`.
- **Only what KI-2 measured.** point-to-plane, `board_weighting = equal`, `fit_scale = true`.
  Otherwise, and for a singular layout or a run made before 1.5, the row states why there is no
  figure instead of showing one.
- **Cross-check (synthetic).** `TranslationGain.MatchesTheScriptThatMeasuredIt` builds a fixed
  three-board layout by the same formula as `scripts/kitti/ki2_layouts.py` and agrees with that
  script's `metrics()` to 1e-9 (5.252829332217 and 1.105032556179). The script was restructured into
  a `main()` so its functions can be imported; its output for seed 2026 is unchanged
  (+0.14 / 0.00 / +0.59 / +0.85 and the same flag rates as the table above).
- **No outcome moved.** `TranslationSensitivityRow.ReportsAFigureAndDecidesNothing` compares the
  outcome computed with the row against the outcome computed without it, for a 1.4-era run, a 1.5
  run, a `board_normals` run and a failing run: equal in all four. The whole suite (195 tests,
  synthetic and dataset flows, every existing outcome assertion) passes unchanged, and the KITTI
  CLI flow still reports the same outcome and candidate labelling.
- **Figures seen so far.** Synthetic nine-board scene 5.8 cm/cm (translation error 0.27 cm, which is
  the point: the figure is not the error); KITTI drive 0119, 11 boards, 4.8 cm/cm. No reading is
  attached to either number.
