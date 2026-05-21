# Run notes: camera_checkerboard_smoke_002 (M4q)

| Field | Value |
|-------|-------|
| Date | 2026-05-21 |
| Branch | `wave/phase1-m4q-real-camera-smoke-run-002` |
| Dataset | `/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002` |
| Work dir | `/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002` |
| Prior | [smoke_001 M4l](camera_checkerboard_smoke_001_m4l.md), [recapture guidance](../camera_checkerboard_recapture_guidance.md) |

No real images or generated YAML under `/tmp` are committed.

## Dataset

| Item | Value |
|------|-------|
| Image count | **104** PNG |
| Image size | **1280 × 720** (verified on `left0.png`) |
| Physical board | 10 columns × 9 rows of **squares** (assumed same as smoke_001) |
| Inner corners used | **rows=8**, **cols=9** |
| `square_size_m` | **0.06** |
| `sensor_id` | `cam0` |
| `timestamp_source` | `none` (placeholder timestamps) |
| Local `dataset.yaml` | Present; `output_root` empty (see helper note below) |

## Helper dry-run

`python3 tools/run_camera_checkerboard_smoke.py --manifest .../dataset.yaml` **failed** with
`manifest missing field: output_root` (local manifest has `output_root: ""`).

Dry-run with repo template
[`examples/camera_checkerboard_dataset_smoke_002.yaml`](../../examples/camera_checkerboard_dataset_smoke_002.yaml)
succeeds and prints the expected three commands (rows **8**, cols **9**, square **0.06**,
1280×720). **Recommend** setting `output_root` in the on-disk `dataset.yaml` before using
the helper with `--execute`.

## Commands run

```bash
export MSCAL_CLI=build/headless-ci/apps/mscal_cli/mscal-cli
IMG=/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002/images
OUT=/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002

rm -rf "$OUT" && mkdir -p "$OUT"

$MSCAL_CLI inspect-dataset --images "$IMG" --image-format image_folder \
  --sensor-id cam0 --out "$OUT/inspect"

$MSCAL_CLI detect-targets-debug --images "$IMG" --image-format image_folder \
  --sensor-id cam0 --target checkerboard \
  --checkerboard-rows 8 --checkerboard-cols 9 --square-size 0.06 \
  --detector opencv_checkerboard --checkerboard-profile default \
  --out "$OUT/detection"

$MSCAL_CLI camera-calibrate \
  --observations "$OUT/detection/target_observations.yaml" \
  --image-width 1280 --image-height 720 --sensor-id cam0 \
  --solver opencv_pinhole --camera-model pinhole --profile default \
  --out "$OUT/calibration"
```

**Robust profile:** not run — default detection already **104/104** (no need).

## Task 4: inspect-dataset

| Field | Value |
|-------|-------|
| Exit code | **0** |
| `frame_count` | 104 |
| `accepted_frame_count` | 104 |
| `image_extension_counts` | `.png`: 104 |
| `timestamps_provided` | false (placeholder) |
| Warnings | `timestamps_not_provided`, `timestamps_are_placeholder` |
| Artifacts | `diagnostics.yaml`, `artifacts.yaml` present and consistent |

## Task 5: detect-targets-debug (default)

| Field | Value |
|-------|-------|
| Exit code | **0** |
| `frame_count` | 104 |
| `successful_frame_count` | **104** |
| `failed_frame_count` | **0** |
| `observation_count` | 104 (7488 corners total in calibration) |
| Failed frames | (none) |
| Contiguous failed segment | **None** |
| Artifacts | `target_detection_summary.yaml`, `target_observations.yaml`, `artifacts.yaml` OK |

Meets M4p acceptance: **≥25** and **≥30** detections; no failed block.

## Task 6: camera-calibrate

| Field | Value |
|-------|-------|
| Exit code | **0** |
| Quality **status** | **passed** |
| `view_count` / `observation_count` | 104 / 7488 |
| fx / fy | 578.15 / 580.01 px |
| cx / cy | 635.35 / 374.19 px |
| Distortion k1–k5 | −0.077, 0.070, −0.00063, −0.00080, −0.035 |
| Solver RMS | **0.535** px |
| Reproj RMSE | **0.535** px |
| Mean / median / **max** | 0.447 / 0.389 / **3.648** px |
| Warnings / rejections | (none) |
| All quality checks | true |

### Top views by max reprojection error

| Frame | max (px) | rmse (px) |
|-------|----------|-----------|
| left18.png | 3.65 | 0.98 |
| left273.png | 3.52 | 0.84 |
| left6.png | 3.42 | 1.40 |
| left274.png | 3.21 | 0.77 |
| left275.png | 2.96 | 0.72 |

Seven views have max error **> 2 px**; one view has rmse **> 1 px** (left6). Worth spot-checking thumbnails; not blocking for smoke validation.

## Comparison to smoke_001

| Metric | smoke_001 | smoke_002 | Improved? |
|--------|-----------|-----------|-----------|
| Images | 31 | 104 | More data |
| Detected | 23 (74%) | **104 (100%)** | **Yes** |
| Failed segment | left10–17 (8) | none | **Yes** |
| Quality | passed | passed | Same gate |
| Solver RMS / RMSE | 1.177 / 1.176 px | **0.535** px | **Yes (~54% lower)** |
| Mean / median error | 0.905 / 0.714 px | **0.447 / 0.389** px | **Yes** |
| Max error | **7.482** px | **3.648** px | **Yes (~51% lower)** |
| fx / fy | ~1546 / ~1536 | ~578 / ~580 | **Different** (see note) |
| k5 | ~−6.35 | ~−0.035 | **Different** |

### Intrinsics note

smoke_002 focal lengths are **much lower** than smoke_001. That likely reflects a
**different camera / lens / resolution scaling** or capture distance, not a pipeline bug.
smoke_001 intrinsics were also **unstable under view dropping** (M4o). Treat smoke_002 as
the **better validation dataset** for detection coverage and reprojection metrics; compare
fx/fy to an independent reference (datasheet, prior calibration, or ruler-based sanity) before
production sign-off.

## Verdict

**smoke_002 clearly improves** over smoke_001 for mscal Phase 1 real-data validation:

- Full detection rate, no dead segment.
- Reprojection errors roughly halved (global and max).
- Quality **passed** with comfortable margin on RMS gate.

Suitable as the **primary real checkerboard reference run** pending optional sign-off review
against external focal-length knowledge.

## Known issues

- Local `dataset.yaml` missing `output_root` breaks the smoke helper until edited.
- Placeholder timestamps only (`inspect-dataset` warnings).
- A few views still show max error 2–3.6 px; review `reprojection_report.yaml` per view.
- fx/fy not cross-validated against hardware in this run.

## Regression (M4q)

- Build: `headless-ci` OK  
- CTest: **33/33** passed  
- Boundary scanner: **0 violations**

## Recommended next branch

**`wave/phase1-m4r-camera-real-data-signoff-review`** — compare smoke_002 intrinsics to
known camera specs, decide production-readiness, and whether to add reprojection max/warning
gates (secondary: `wave/phase1-m4r-camera-quality-reprojection-gates`).
