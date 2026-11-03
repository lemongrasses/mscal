# Validation-reliability cycle 2: intrinsics model validity over the image (KI-7), LiDAR candidate results (2026-11-04)

Owner request (2026-11-04): KI-7 still lets three gross intrinsics errors pass; a distortion model that folds
inside the usable image must not be only Advisory; checks from image coverage and model validity, no
threshold tuning for the benchmark. LiDAR: adoption stays possible for research and comparison, but candidate
results must be clearly separated from formal accuracy acceptance. Checks, thresholds and method were fixed
in `benchmark_plan.md` addendum 2 (commit 48e8b25) before any regression run.

**Evidence type:** reference-tool comparison (no ground truth), as in the benchmark. Raw records under
`~/mscal_bench/cycle2_*` (outside the repository); scripts `scripts/bench/revalidate.py`,
`compare_cycle2.py`, `area_errors.py`.

## What changed (code)

| Commit | Change | Calibration results |
|---|---|---|
| 96f4e24 | intrinsics validator 1.2: area of use (valid image radius from the calibration images, or declared by the task), `radial_coverage` (Required), `distortion_monotonic` over the area of use (Required), `coverage_fraction` within the lit radius, `extrapolation_ratio` relative to the area of use; area of use in the validation, CLI, `calibration.json` and YAML exports, GUI acceptance editor | unchanged (validator only) |
| 6eed8e9 | LiDAR kinds are **candidate results** on every surface; export status `candidate` (`calibration.json` v3; v1/v2 still read) | unchanged; validation logic unchanged |

## Method

The 283 sealed intrinsics runs and the 53 camera–IMU runs (control) of the benchmark were re-validated
with validator 1.2 (new validation records; runs untouched): accuracy and solver success are those of the
baseline by construction, every change in acceptance is a validation-logic change. The first pass ran on
96f4e24 while the binary was rebuilt with 6eed8e9's wording change near its end; a second, confirmatory pass
on 6eed8e9 gave identical outcomes and failing checks for 336 of 336 runs.

## Results

### Camera intrinsics (283 runs, 269 with a reference)

| Validator | passed | gross errors (> 10 px RMS) passed | false acceptance (1 px criterion) | false rejection |
|---|---|---|---|---|
| 1.0 (benchmark baseline) | 260 | 128 | 260 | 0 |
| 1.1 (cycle 1) | 118 | 3 | 118 | 0 |
| **1.2** | **13** | **0** | **13** | **0** |

| Family | 1.1 → 1.2 | runs | failing checks |
|---|---|---|---|
| TUM-VI 512 | passed → failed | 92 | `radial_coverage` (38), `radial_coverage` + `distortion_monotonic` (54) |
| TUM-VI 1024 | passed → failed | 11 | `radial_coverage` (4), + `distortion_monotonic` (7) |
| TUM-VI 1024 | passed → passed | 1 | (subset1: its data reaches 593 px of 679) |
| EuRoC | passed → failed | 3 | `distortion_monotonic` (the `estimate_k3` runs: fold before the lit corners) |
| EuRoC | passed → passed | 24 | |
| KITTI, own capture | failed → failed | 147 | unchanged (KI-5 checks) |

The three KI-7 cases now fail `radial_coverage` (and the two near ones as well).

**Cost, stated in the plan before the run:** 88 runs within 3 px (central-90 % RMS) that passed 1.1 are
rejected (TUM-VI 87, EuRoC k3 1). TUM-VI images are lit to the corners (rays ≈ 100° off the axis), while no
planar-target view in any TUM-VI recording reaches beyond ≈ 80°; the outer band of the image is not
determined by the data, so those results are not validated **for the whole image**. They pass for a declared
area of use (dataset e2e: TUM-VI 512 at r ≤ 280 px, 1024 at r ≤ 560 px, ≈ 84°; the validation and exports
say "validated within r ≤ … px").

### Secondary measure: inside and beyond the data (`area_errors.py`)

RMS model difference to the reference inside the supported radius R_s and between R_s and the valid image
radius, leaving out pixels where the reference itself folds:

| Family | `radial_coverage` | runs | inside R_s: median (max) | R_s … R_valid: median (max) | valid area beyond R_s |
|---|---|---|---|---|---|
| EuRoC | passed | 14 | 3.52 (6.35) px | 4.19 (12.49) px | 4 % |
| TUM-VI 512 | failed | 96 | 0.97 (4.44) px | 4.50 (222) px | 36 % |
| TUM-VI 1024 | failed | 11 | 0.80 (1.04) px | 3.14 (6.05) px | 23 % |
| TUM-VI 1024 | passed | 1 | 0.93 px | 9.63 px | 8 % |

Inside the data the rejected TUM-VI results are good; beyond it they range from a few to 222 px (the KI-7
cases: 188–222 px). **Limitation:** the one-grid-cell band that `radial_coverage` allows beyond the data can
still hold several pixels of extrapolation error against the reference (TUM-VI 1024 subset1: 9.6 px RMS over
8 % of the image; EuRoC up to 12.5 px, whose inside error is already 3.5 px against a reference from another
recording). The reference is itself extrapolated there; not retuned (plan rule).

### Camera–IMU (control, 53 runs)

Unchanged: 53 of 53 identical outcomes. The benchmark's camera–IMU cases import the reference intrinsics.
In a user workflow camera–IMU needs passing (adopted) intrinsics: for a TUM-VI-like fisheye that means
declaring the area of use or importing intrinsics; for EuRoC the default model (no k3) passes and the
dataset e2e camera–IMU result is 0.33° / 9.1 mm from EuRoC's T_BS (guards unchanged; with k3 it was
0.08° / 10 mm, but k3 now fails `distortion_monotonic`).

## LiDAR: candidate results

Every surface uses one vocabulary: "passed — candidate result: checks only, accuracy not formally accepted",
"Adopted as candidate — accuracy not formally accepted", "Checks passed — can be adopted as a candidate",
`calibration.json` status `candidate` with `accuracy_acceptance.result_class: candidate`, "CANDIDATE export"
(CLI, GUI), HTML banner "Candidate result — accuracy not formally accepted … not a formally accepted
calibration". Adoption and export stay possible (research and comparison). Tests: `test_consistency`
(no CLI line shows an unqualified "passed"/"formal" for LiDAR), `test_lidar_camera_e2e` (record, exports,
v3 and v2 import), GUI labels.

## Verification

- `scripts/dev.sh build && scripts/dev.sh test`: 157 of 157 (synthetic; dataset tests with `MSCAL_DATASETS`:
  `e2e_cli_datasets` passed, reference-tool comparison); GUI dataset flows (`MSCAL_GUI_DATASET_FLOWS=1`,
  4 of 4) passed; headless `-Werror` build clean.
- Synthetic fixtures now put the board into the image corners and edges (`testing::push_to_edges`), as a
  real calibration recording does; their known-answer tolerances are unchanged.
- New tests: `CameraIntrinsics.ValidImageRadiusFollowsTheLitArea`,
  `EngineTest.CentralDataFailsRadialCoverageUnlessTheAreaOfUseIsDeclared` (synthetic).
- `CaptureTest.EurocCamApril` (dataset): the 101 frames the capture window accepts pass validator 1.2 with the
  default model (`radial_coverage` passes); with k3 only `distortion_monotonic` fails.
- ARM64 (emulated container with the Jetson's OpenCV 4.8.0, not the real Jetson): `scripts/docker_check.sh` on
  3ad1374 (this cycle's last code commit): build ok (1038 s), 134 of 134 tests passed, container removed.

## Decisions for the owner

1. **The one-cell band** beyond the data (`radial_coverage` tolerance = the coverage grid's cell) lets a few
   pixels of extrapolation through (above). Keep it, or require the data to reach the edge of the area of
   use (stricter: EuRoC passes would then depend on corner views)?
2. **TUM-VI-like fisheyes** need either target views at extreme tilt (to reach ≈ 100°) or a declared area of
   use. The capture window could show the radial reach live (next GUI step proposed below).
