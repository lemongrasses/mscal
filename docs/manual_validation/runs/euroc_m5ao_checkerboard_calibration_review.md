# EuRoC cam_checkerboard cam0 calibration review — M5ao

| Field | Value |
|-------|-------|
| Date | 2026-06-12 |
| Branch | `wave/phase1-m5ao-euroc-checkerboard-calibration-review` |
| Base commit | `40b4e8e` (`wave/phase1-m5an-target-observations-int64-timestamp`) |
| Dataset | `/home/point001/lemongrass/datasets/mscal/calibration_datasets/cam_checkerboard` |
| Observations input | `/tmp/mscal_euroc_review/m5am/cam_checkerboard_cam0_detection/target_observations.yaml` |
| Work root (`/tmp` only) | `/tmp/mscal_euroc_review/m5ao` |
| CLI | `build/headless-ci/apps/mscal_cli/mscal-cli` |

Related: [M5am smoke](euroc_m5am_real_dataset_smoke.md),
[M5an int64 fix](euroc_m5an_int64_timestamp_fix.md),
[EuRoC dataset review](../euroc_calibration_dataset_review.md),
[View selection design](../../target_observation_view_selection_design.md) (M5ap).

No subset YAML, calibration outputs, or EuRoC images are committed.

---

## 1. Inputs

### M5am detection (`target_observations.yaml`)

| Item | Value |
|------|------:|
| Source | M5am `detect-targets-debug`, `cam_checkerboard/mav0/cam0`, `euroc_camera`, robust 7×6 @ 0.06 m |
| Successful views in YAML | **1735** |
| Failed frames (metadata) | 641 |
| Corners per view | **42** (7×6) — all views |
| Total corners | **72 870** |
| `frame_index` range | 200 – 2283 |
| Timestamp range | `1403709004187836928` – `1403709108337837056` ns (~104.15 s) |
| Parseable by M5an reader | **yes** (int64 `timestamp_ns`) |

### Target config (`checkerboard_7x6.yaml`)

| Field | Value |
|-------|------:|
| Inner cols / rows | 6 / 7 |
| Square spacing | 0.06 m |
| Matches detection `target_config` | yes |

### Camera `sensor.yaml` reference (`mav0/cam0/sensor.yaml`)

**Important:** this local EuRoC bundle `sensor.yaml` does **not** contain factory
intrinsics or distortion — only metadata below.

| Field | Value |
|-------|-------|
| `sensor_type` | `camera` |
| `comment` | VI-Sensor cam0 (MT9M034) |
| `resolution` | **752 × 480** |
| `rate_hz` | **20** |
| `T_BS` | 4×4 body-to-sensor extrinsics (not used by intrinsics-only CLI) |
| Intrinsics (fx, fy, cx, cy) | **not present** |
| Distortion model / coefficients | **not present** |

**Model note:** mscal `camera-calibrate` uses **pinhole + radtan** (`opencv_pinhole`).
EuRoC `sensor.yaml` does not declare a distortion model, so numeric intrinsic
comparison against `sensor.yaml` is **not possible** for this dataset. Resolution
and frame rate are the only direct reference fields.

---

## 2. Subset generation (`/tmp/mscal_euroc_review/m5ao/subsets/`)

| Subset | Rule | Views |
|--------|------|------:|
| `first20` | First 20 successful observations in YAML order | 20 |
| `uniform100` | Indices `round(i * (1734/99))` for `i = 0..99` over observation list | 100 |
| `uniform200` | Same rule with 200 samples | 200 |
| `max_spread100` | Sort by `frame_index`, then uniform index sampling | 100 |

`uniform100` and `max_spread100` selected the **same 100 views** (observations are
already ordered by capture sequence / `frame_index`).

---

## 3. Calibration commands

```bash
mscal-cli camera-calibrate \
  --observations <subset_yaml> \
  --image-width 752 --image-height 480 \
  --sensor-id cam0 \
  --solver opencv_pinhole --camera-model pinhole --profile default \
  --out /tmp/mscal_euroc_review/m5ao/calibration_<subset>
```

Full run (optional):

```bash
timeout 45m mscal-cli camera-calibrate \
  --observations /tmp/.../target_observations.yaml \
  ... --out /tmp/.../calibration_full1735
```

---

## 4. Results

| Run | Views | Time (s) | Exit | Quality | fx | fy | cx | cy | RMS | Reproj RMSE | Reproj max | Residual max | Outliers |
|-----|------:|---------:|-----:|---------|---:|---:|---:|---:|----:|------------:|-----------:|-------------:|---------:|
| first20 | 20 | **1.2** | 0 | passed_with_warnings | 706.67 | 698.20 | 370.17 | 258.97 | 0.664 | 0.664 | 7.58 | 7.58 | 7 |
| uniform100 | 100 | **109.8** | 0 | passed_with_warnings | 461.20 | 459.73 | 361.33 | 247.86 | 0.562 | 0.562 | 8.87 | 8.87 | 34 |
| max_spread100 | 100 | **109.7** | 0 | passed_with_warnings | 461.20 | 459.73 | 361.33 | 247.86 | 0.562 | 0.562 | 8.87 | 8.87 | 34 |
| uniform200 | 200 | **923.6** | 0 | passed_with_warnings | 461.39 | 459.91 | 361.48 | 247.79 | 0.635 | 0.635 | 8.85 | 8.85 | 84 |
| full1735 | 1735 | **≥2700** (45 m timeout) | **124** | — | — | — | — | — | — | — | — | — | — |

All completed subset runs wrote six production files + `artifacts.yaml`; indexed
paths verified.

### Quality warnings (typical)

- `reprojection_max_error_px` > 5 px (default profile warning)
- `worst_view_rmse_px` > 2 px on some subsets
- `uniform200`: 11/200 views exceed per-view max-error fraction threshold
- No `rejection_reasons`; status remains **passed_with_warnings**

### Radtan distortion (uniform100)

`k1≈-0.311`, `k2≈0.126`, `p1≈2.7e-5`, `p2≈6.7e-5`, `k3≈-0.027`

---

## 5. Comparison with `sensor.yaml`

| Quantity | `sensor.yaml` | uniform100 estimate | Notes |
|----------|---------------|---------------------|-------|
| Width × height | 752 × 480 | 752 × 480 (CLI) | Match |
| `rate_hz` | 20 | ~20 (sequence) | Match |
| fx / fy | **N/A** | 461.2 / 459.7 | No reference in bundle |
| cx / cy | **N/A** | 361.3 / 247.9 | Near image centre (376, 240) — qualitative only |
| Distortion | **N/A** | radtan (5 coeffs) | Model not declared in `sensor.yaml` |

**first20 is not representative:** fx/fy ~707/698 diverge strongly from uniform100
(~461/460). Early-sequence views (frames 200–219) cover a narrow motion segment with
fewer pose diversities.

**uniform100 / uniform200** agree on focal length within ~0.2% but RMS rises with
more views (0.562 → 0.635) as additional weak poses enter the solve.

---

## 6. Residual review (uniform100 — best practical subset)

### Top views by `max_error_px`

| frame_index | timestamp_ns (truncated) | view RMSE | max px |
|------------:|--------------------------|----------:|-------:|
| 2043 | …096337837057 | 2.82 | **8.87** |
| 235 | …005937837056 | 3.76 | 8.01 |
| 1269 | …057637837056 | 2.44 | 7.81 |
| 428 | …015587836928 | 1.07 | 6.45 |
| 218 | …005087836928 | 1.04 | 6.08 |

Worst views cluster in segments **200–399** and **1200–1399** / **2000–2199** (motion
log segments with partial board visibility or extreme pose).

### Top corners

Worst residuals are predominantly **top-row corners** (`row=0`, ids 0–4) on frames
235, 2043, 1269 — consistent with partial visibility / foreshortening at sequence edges.

### GUI review

`uniform100` outputs under `/tmp/.../calibration_uniform100/` are suitable for
`mscal-gui` `camera_calibration_review` (intrinsics, quality, reprojection table,
residual overlay) without re-running calibration.

---

## 7. Full 1735-view runtime

| Attempt | Elapsed | Exit | Outputs |
|---------|--------:|-----:|---------|
| M5an full | ~34 min (stopped) | — | none (CLI writes at end) |
| M5ao `timeout 45m` | **45 min** | **124** | **none** |

OpenCV solve time scales super-linearly: 200 views ≈ 15 min, so full 1735 views is
**impractical** in interactive review without subsetting or future streaming output.

---

## 8. Conclusions

| Question | Answer |
|----------|--------|
| EuRoC checkerboard `camera-calibrate` unblocked after M5an? | **Yes** — all subset runs exit 0 |
| Most useful subset today? | **`uniform100`** (~110 s, stable fx/fy, lowest RMS among tested) |
| Is full 1735-view calibration practical? | **No** for routine review (≥45 min, no partial outputs) |
| Next blocker? | **View selection / quality filtering** (not parser, not adapter) |

**Frame selection recommendation:** Do **not** use `first20` or arbitrary early
segments. Prefer **uniform sampling (~100 views)** or future **quality-based view
picking**. `uniform200` adds runtime with modest intrinsic stability but worse RMS.

AprilGrid sequences remain detector-blocked. `sensor.yaml` intrinsics are not available
in this bundle for automated delta checks.

---

## 9. Recommended next branch

**Done (M5ap/M5aq):** [View selection design](../../target_observation_view_selection_design.md)
+ **`select-target-observations` CLI** — [EuRoC smoke](euroc_m5aq_selector_cli_smoke.md)
matches manual `uniform100` (fx/fy 461/460, RMS 0.562 px).

**Next:** coverage-selection design or **`wave/phase1-m5as-aprilgrid-target-model`** per [AprilGrid design](../../aprilgrid_detector_design.md).

Alternative: **`wave/phase1-m5aq-aprilgrid-detector-design`** for `cam_april` sequences.
