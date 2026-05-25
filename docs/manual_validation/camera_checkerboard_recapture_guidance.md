# Camera checkerboard recapture guidance

Guidance for collecting a **better real checkerboard image dataset** for mscal
camera intrinsics validation (second smoke run). This is **documentation only**;
it does not change calibration, detection, or quality gates.

Related workflow: [`camera_checkerboard_smoke.md`](camera_checkerboard_smoke.md).  
Prior findings: [smoke_001 review](runs/camera_checkerboard_smoke_001_review.md),
[detection review](runs/camera_checkerboard_smoke_001_detection_review.md),
[view filtering review](runs/camera_checkerboard_smoke_001_view_filtering_review.md).

## 1. Purpose

Use this document when preparing **`camera_checkerboard_smoke_002`** (or any
follow-up real dataset) so that:

- Checkerboard detection succeeds on most frames.
- Calibration quality gates pass with **trustworthy** intrinsics, not only low RMS.
- Per-view reprojection outliers are rare enough to review individually.

The first smoke dataset (`camera_checkerboard_smoke_001`) remains valuable for
**pipeline smoke testing**; it is **not** sufficient for production calibration
sign-off without recapture or independent focal-length validation.

## 2. Lessons from `camera_checkerboard_smoke_001`

| Finding | Detail |
|---------|--------|
| Images collected | 31 × PNG, 1280×720 |
| Correct geometry | Inner **8×9** corners, square size **0.06 m** (physical board: 10×9 squares) |
| Detection | **23/31** successful; **left10–left17** failed (`checkerboard not found`) |
| Weak reprojection (detected) | **left7–left9**, **left18–left19** (max up to **7.48 px** on left9) |
| Quality | `passed` on 23 views; RMS ~1.18 px |
| View filtering experiment (M4o) | Dropping weak views **lowered RMSE** but **fx shifted ~40%** (1546 → 883–1123) and **k5** changed drastically — metrics alone are misleading |
| Conclusion | Problem is **capture quality / segment coverage**, not missing a filter knob. Recapture or replace the degraded **left7–left17** segment. |

Contiguous failure and high reprojection on adjacent frames indicate one
**degraded capture segment** (blur, exposure, partial board, or motion), not
random outliers.

## 3. Required capture metadata

Record these **before** running mscal (in `dataset.yaml` or lab notes):

| Field | Example | Notes |
|-------|---------|-------|
| `sensor_id` | `cam0` | Maps to `camera:cam0` in YAML |
| Image width / height | 1280 / 720 | Must match decoded PNGs |
| Physical board | 10 cols × 9 rows of **squares** | See geometry warning below |
| Inner rows / cols | 8 / 9 | Passed to `--checkerboard-rows/cols` |
| `square_size_m` | `0.06` | Meters, measured on the printed board |
| Image folder | `.../images/` | All frames same resolution |
| Timestamps | optional | `timestamps.csv` for `inspect-dataset` only |

## 4. Checkerboard geometry warning

mscal and OpenCV use **inner-corner** counts (`patternSize`), **not** square counts.

If the physical board has **10 columns × 9 rows of squares**:

```text
inner_cols = 9    # corners per row (horizontal)
inner_rows = 8    # corners per column (vertical)
```

CLI:

```bash
--checkerboard-rows 8 --checkerboard-cols 9
```

Manifest / `dataset.yaml`:

```yaml
checkerboard:
  inner_rows: 8
  inner_cols: 9
  square_size_m: 0.06
```

Wrong geometry produces zero detections or plausible-looking but wrong intrinsics.

## 5. Recommended number of images

| Goal | Usable detections (after `detect-targets-debug`) |
|------|--------------------------------------------------|
| Minimum smoke test | **15–20** |
| Better calibration review | **30–50** |
| Collect extra | Shoot more than you need; discard bad frames before calibration |

Avoid a **single continuous sweep** if focus, exposure, or lighting drifts mid-sequence
(the smoke_001 **left** segment showed detection loss after weak detected frames).

## 6. Recommended view diversity

Aim for **varied board pose and position**; do not use 30 nearly identical fronto-parallel shots.

| Category | Examples |
|----------|----------|
| Position | Center; near each **corner** of the image; along **edges** (board fully in frame) |
| Orientation | Tilt about **x** and **y**; moderate **roll** |
| Distance | **Near** (large board) and **far** (smaller board, still all inner corners visible) |
| Coverage | Mix scales and angles — not all frames with the same homography |

Include some views where the board is **off-center** but every inner corner is visible.

## 7. Image quality requirements

Each frame should satisfy:

- Board **fully visible**; all **inner corners** in the image.
- **No motion blur** — stop or move slowly; short exposure if possible.
- **In focus** across the board plane.
- **No strong glare** or specular blow-out on white squares.
- **Balanced exposure** — avoid clipped highlights or crushed shadows.
- **Enough contrast** between black and white squares.
- **Moderate tilt** — avoid extreme foreshortening where squares collapse to lines.
- **Sufficient board size** — board should occupy a reasonable fraction of the image (not a tiny patch).

Discard frames that fail these checks **before** running calibration, even if detection sometimes succeeds.

## 8. Capture checklist (operational)

- Lock **focus** and **exposure** when the camera allows it.
- Use **stable lighting**; avoid auto-exposure hunting between frames.
- **Pause** at each pose; do not capture while moving.
- After capture, **visually review** thumbnails; note any blur or partial board.
- Remove obviously bad frames from `images/` before detection.
- Re-shoot any pose segment that shows repeated detection failures.

## 9. Suggested dataset layout

```text
/home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002/
  images/
    frame_0001.png
    frame_0002.png
    ...
  dataset.yaml          # copy from examples/camera_checkerboard_dataset_smoke_002.yaml
  timestamps.csv        # optional
```

Work directory for CLI outputs (not committed):

```text
/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002/
  inspect/
  detection/
  calibration/
```

## 10. Suggested manifest

Copy [`examples/camera_checkerboard_dataset_smoke_002.yaml`](../../examples/camera_checkerboard_dataset_smoke_002.yaml)
and edit paths if your layout differs. Default geometry matches smoke_001 unless
the physical board or camera resolution changes.

```bash
python3 tools/run_camera_checkerboard_smoke.py \
  --manifest /home/point001/lemongrass/datasets/mscal/camera_checkerboard_smoke_002/dataset.yaml
```

**smoke_002 outcome (2026-05-21):** 104/104 detections, RMSE ~0.54 px, max ~3.65 px —
meets the targets below. See
[`runs/camera_checkerboard_smoke_002.md`](runs/camera_checkerboard_smoke_002.md).

**Phase 1 reference (M4s):** [`camera_checkerboard_smoke_002`](runs/camera_checkerboard_smoke_002_reference_freeze.md)
is the frozen real-data validation reference.

**External reference (M4r/M4s):** Third-party calibration used the **same board geometry**
but a **subset of images**, not the full smoke_002 set. The ~8–9% focal-length gap is
**not** treated as a mscal solver error. See
[`runs/camera_checkerboard_smoke_002_external_reference_comparison.md`](runs/camera_checkerboard_smoke_002_external_reference_comparison.md).
Solver-level conclusions require a **workflow-equivalent** comparison (same images and views).

Set `output_root` in `dataset.yaml` (non-empty) so `run_camera_checkerboard_smoke.py` can
dry-run/execute; an empty `output_root` fails manifest validation.

## 11. Acceptance criteria for the next smoke run

| Step | Criterion |
|------|-----------|
| `inspect-dataset` | Loads all frames; no decode errors |
| `detect-targets-debug` | **≥ 25** successful frames, ideally **30+**; **no long contiguous failed block** |
| `camera-calibrate` | Exit **0** |
| `quality.yaml` | `passed` or `passed_with_warnings` (default profile) |
| `reprojection_report.yaml` | RMSE **preferably below** smoke_001 baseline (~1.18 px); **review `max_error_px`** even if quality passes |
| Sanity (manual) | If you drop **2–3** worst views in a one-off YAML experiment, **fx/fy should not shift by tens of percent** (see M4o); large drift means poses or capture are still poor |
| Max error review | **`quality: passed` does not imply low per-view max error** — always read `reprojection_report.yaml` (smoke_001 max 7.5 px while passed) |

Record results in `docs/manual_validation/runs/camera_checkerboard_smoke_002.md` (text only; no images or `/tmp` YAML in git).

## Capture review checklist

### Before capture

- [ ] Inner rows/cols and square size written down and verified on the physical board
- [ ] Camera resolution and `sensor_id` decided
- [ ] Focus/exposure strategy chosen (fixed preferred)
- [ ] Lighting stable; board flat and undamaged

### During capture

- [ ] Pause at each pose; no motion during shutter
- [ ] Vary position, tilt, distance, and roll per Section 6
- [ ] Watch for glare, blur, or corners leaving the frame

### After capture

- [ ] Visual pass over all thumbnails
- [ ] Delete or re-shoot blurred, partial, or overexposed frames
- [ ] No long run of frames with the same obvious defect

### Before running mscal

- [ ] `dataset.yaml` paths and geometry filled in
- [ ] `images/` contains only kept frames
- [ ] Optional `timestamps.csv` matches filenames if used

### After calibration

- [ ] Read `quality.yaml` status and `rejection_reasons`
- [ ] Inspect worst views in `reprojection_report.yaml`
- [ ] Compare intrinsics plausibility (fx, fy, principal point, distortion magnitude)
- [ ] Do not sign off on production use if max error remains very high or M4o-style filtering still swings fx by >10–15%

## Known limitations

- Guidance assumes pinhole / radtan (`opencv_pinhole`) and checkerboard detection only.
- No automatic bad-frame removal in mscal; curation is manual.
- Acceptance thresholds are recommendations, not enforced in CI for real datasets.

## Next milestone

After collecting `camera_checkerboard_smoke_002`, run the smoke workflow and document outcomes on branch **`wave/phase1-m4q-real-camera-smoke-run-002`**.
