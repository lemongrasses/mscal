# Manual validation: real checkerboard camera calibration smoke test

This workflow runs the **existing** two-step camera pipeline on a **small real
checkerboard image folder** stored **outside** the repository (or under a local
ignored path). It does **not** use a one-shot command; detection and calibration
remain separate CLI steps.

**Phase 1 reference run:** [`camera_checkerboard_smoke_002`](runs/camera_checkerboard_smoke_002_reference_freeze.md)
(104/104 detection, RMSE ~0.54 px). Status summary:
[`camera_phase1_status.md`](camera_phase1_status.md).

**Recapturing data?** See [`camera_checkerboard_recapture_guidance.md`](camera_checkerboard_recapture_guidance.md)
for lessons from smoke_001, capture checklist, and acceptance criteria for new datasets.

**External tool comparisons** must use the **same image and view set** as mscal before
drawing solver-level conclusions (smoke_002 external reference used a subset only).

## Pipeline

```text
<dataset_root>/images/*.png
        │
        ▼
  mscal-cli inspect-dataset          (optional sanity check)
        │
        ▼
  mscal-cli detect-targets-debug     → target_observations.yaml
        │
        ▼
  mscal-cli camera-calibrate         → result.yaml, quality.yaml,
                                       reprojection_report.yaml, artifacts.yaml
```

`camera-calibrate` reads **`target_observations.yaml` only**. It does **not**
load image folders or run target detection.

## Recommended external dataset layout

```text
<dataset_root>/
  images/
    frame_0001.png
    frame_0002.png
    ...
  timestamps.csv          # optional (for inspect-dataset only)
  dataset.yaml            # optional copy of examples/camera_checkerboard_dataset.yaml
```

### Minimum metadata you must know

| Field | Meaning |
|-------|---------|
| Image directory | Path to `images/` |
| Inner rows | Checkerboard **inner-corner** rows (OpenCV `patternSize.height`) |
| Inner cols | Checkerboard **inner-corner** columns (OpenCV `patternSize.width`) |
| Square size | Physical square size in **meters** |
| Image width / height | Pixel size of decoded images (same for all frames) |
| Sensor id | e.g. `cam0` → `camera:cam0` in YAML |

### Optional timestamp sidecar

Used only with **`inspect-dataset`** (`--timestamp-source sidecar_csv`).

```csv
filename,t
frame_0001.png,0.000
frame_0002.png,0.100
frame_0003.png,0.200
```

`detect-targets-debug` does not accept a timestamp sidecar today; observations
use placeholder timestamps unless a future CLI option adds sidecar support.

### Data quality recommendations

- **10–30 images** minimum for a smoke test (more is better for production).
- Checkerboard at **different positions** and **tilts** (not only fronto-parallel).
- **Near/far** distance variation and some **in-plane rotation**.
- Avoid motion blur, heavy overexposure, and strong reflections.
- **All inner corners** must be visible in each accepted frame.
- Use **inner-corner** rows/cols, **not** square counts. If the board is
  described in **square** counts, convert before passing CLI flags:

  ```text
  inner_cols = square_cols - 1
  inner_rows = square_rows - 1
  ```

  Example: a **10×9 square** board → `--checkerboard-cols 9 --checkerboard-rows 8`.
  See [`runs/camera_checkerboard_smoke_001_m4l.md`](runs/camera_checkerboard_smoke_001_m4l.md)
  for the official smoke_001 run.

## Prerequisites

- Built `mscal-cli` (see repository `README.md`).
- Edited manifest: copy [`examples/camera_checkerboard_dataset.yaml`](../../examples/camera_checkerboard_dataset.yaml) and set absolute paths.

Set once per shell:

```bash
export MSCAL_CLI=/path/to/mscal/build/headless-ci/apps/mscal_cli/mscal-cli
export DATASET_ROOT=/path/to/your/checkerboard_dataset
export WORK_DIR=/tmp/mscal_camera_smoke    # or another local ignored path
```

Replace placeholder values:

- `INNER_ROWS`, `INNER_COLS`, `SQUARE_SIZE_M`, `WIDTH`, `HEIGHT` from your board and camera.

## Step 1: Inspect image dataset (recommended)

Confirms the image folder loads, frame count, and optional timestamps.

```bash
mscal-cli inspect-dataset \
  --images "${DATASET_ROOT}/images" \
  --image-format image_folder \
  --sensor-id cam0 \
  --out "${WORK_DIR}/inspect"
```

With optional timestamp sidecar:

```bash
mscal-cli inspect-dataset \
  --images "${DATASET_ROOT}/images" \
  --image-format image_folder \
  --sensor-id cam0 \
  --timestamp-source sidecar_csv \
  --timestamp-file "${DATASET_ROOT}/timestamps.csv" \
  --out "${WORK_DIR}/inspect"
```

**Outputs:** `diagnostics.yaml`, `artifacts.yaml` under `${WORK_DIR}/inspect`.

Review `diagnostics.yaml` for frame count, decode issues, and timestamp warnings.

## Step 2: Run checkerboard detection

```bash
mscal-cli detect-targets-debug \
  --images "${DATASET_ROOT}/images" \
  --image-format image_folder \
  --sensor-id cam0 \
  --target checkerboard \
  --checkerboard-rows INNER_ROWS \
  --checkerboard-cols INNER_COLS \
  --square-size SQUARE_SIZE_M \
  --detector opencv_checkerboard \
  [--checkerboard-profile default|robust] \
  --out "${WORK_DIR}/detection"
```

Optional diagnostics: `python3 tools/inspect_checkerboard_images.py
"${DATASET_ROOT}/images"` (OpenCV required; see M4n run note for example tags).

Optional `--checkerboard-profile robust` enables stronger OpenCV
`findChessboardCorners` flags (`FILTER_QUADS`, `CLUSTERING`) on top of the
default adaptive-threshold + normalize path. It is **diagnostic only** and does
not guarantee recovery of failed frames.

**Outputs under `${WORK_DIR}/detection`:**

- `target_observations.yaml` — input for calibration
- `target_detection_summary.yaml` — frame success/fail counts
- `artifacts.yaml`

Check `target_detection_summary.yaml` for `successful_frame_count` and
`failed_frames`. If most frames fail, fix board geometry or image quality before
calibrating.

After calibration, inspect `reprojection_report.yaml` for per-view outliers. If a
small set of views dominates `max_error_px` or per-view RMSE, review those frames
before trusting intrinsics for production—even when `quality.yaml` status is
`passed`. Future tooling may support explicit view exclusion; see
[M4o filtering review](runs/camera_checkerboard_smoke_001_view_filtering_review.md).

## Step 3: Calibrate intrinsics

```bash
mscal-cli camera-calibrate \
  --observations "${WORK_DIR}/detection/target_observations.yaml" \
  --image-width WIDTH \
  --image-height HEIGHT \
  --sensor-id cam0 \
  --solver opencv_pinhole \
  --camera-model pinhole \
  --profile default \
  --out "${WORK_DIR}/calibration"
```

**Outputs under `${WORK_DIR}/calibration`:**

| File | Role |
|------|------|
| `result.yaml` | `mscal.camera_intrinsics.v1` — fx, fy, cx, cy, distortion |
| `quality.yaml` | `mscal.quality_report.v1` — gates and status |
| `reprojection_report.yaml` | Diagnostic per-view reprojection (solvePnP per view) |
| `artifacts.yaml` | Index of the three artifacts above |

Exit **0** if quality is `passed` or `passed_with_warnings`; **3** if quality
`failed` (files are still written when calibration succeeds).

## Interpreting `quality.yaml`

A `status` of **passed** means default **quality gates** succeeded on the views that
reached calibration. It does **not** mean the calibration is production-approved.
Inspect `reprojection_report.yaml`, detection coverage (`successful_frame_count`),
and weak views before using intrinsics as final sensor parameters.

Canonical `status` values:

- `passed` — all default-profile gates OK
- `passed_with_warnings` — calibration usable; review `warnings` (relaxed profile may warn on principal point)
- `failed` — see `rejection_reasons`; do not treat intrinsics as validated

Key `checks` fields: `minimum_view_count_ok`, `minimum_observation_count_ok`,
`rms_reprojection_error_ok`, `principal_point_in_image_ok`, `result_success_ok`.

Try `--profile relaxed` only for short/debug runs; production validation should
use `default`.

## Interpreting `reprojection_report.yaml`

Diagnostic only; does not change `result.yaml`. Compare `rmse_px` and per-view
`rmse_px` / `mean_error_px` to expected board noise. Large errors on specific
views often indicate motion blur, partial board visibility, or wrong rows/cols.

## Common failure causes

| Symptom | Likely cause |
|---------|----------------|
| No corners detected | Wrong **inner** rows/cols; confused with square count |
| Few successful frames | Blur, exposure, board too small/large, corners out of frame |
| Quality `failed` — low view count | Too few images or many detection failures |
| Quality `failed` — high RMS | Wrong square size, bad detections, or poor poses |
| Principal point outside image | Wrong **width/height** passed to `camera-calibrate` |
| Solver failure | Empty observations; inconsistent YAML |
| Huge reprojection errors | Mismatched board geometry vs. images |

## Helper script (optional)

[`tools/run_camera_checkerboard_smoke.py`](../../tools/run_camera_checkerboard_smoke.py)
reads a manifest YAML and prints the three commands (dry-run by default):

```bash
python3 tools/run_camera_checkerboard_smoke.py \
  --manifest /path/to/my_dataset.yaml

python3 tools/run_camera_checkerboard_smoke.py \
  --manifest /path/to/my_dataset.yaml \
  --mscal-cli "${MSCAL_CLI}" \
  --execute
```

## What not to commit

Do **not** commit into `mscal`:

- Large image datasets (PNG/JPEG folders)
- `${WORK_DIR}` outputs (`target_observations.yaml`, calibration YAML, etc.)
- Real `timestamps.csv` from production captures

Only **small synthetic** fixtures belong under `tests/fixtures/`. Keep real
data on disk outside the repo or under ignored paths (`datasets/`, `smoke_out/`,
etc.).

## Limitations (current Phase 1)

- Pinhole / radtan only (`opencv_pinhole`)
- Checkerboard detection only (no AprilGrid / ArUco / ChArUco in this smoke path)
- No GUI; no fused detect+calibrate command
- No fisheye model

## Next step

Phase 1 camera MVP review is **closed** with smoke_002 frozen. New datasets should
follow recapture guidance and be recorded under `docs/manual_validation/runs/`.
Engineering follow-ups: see [`camera_phase1_status.md`](camera_phase1_status.md).
