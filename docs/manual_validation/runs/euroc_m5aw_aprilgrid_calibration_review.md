# EuRoC AprilGrid calibration review — M5aw

| Field | Value |
|-------|-------|
| Date | 2026-06-15 |
| Branch | `wave/phase1-m5aw-euroc-aprilgrid-calibration-review` |
| Base commit | `6adb28f` (`wave/phase1-m5av-aprilgrid-corner-ordering-fix`) |
| Dataset root | `/home/point001/lemongrass/datasets/mscal/calibration_datasets` |
| Work root (`/tmp` only) | `/tmp/mscal_euroc_review/m5aw` |
| CLI | `build/headless-ci/apps/mscal_cli/mscal-cli` |
| Build preset | `headless-ci` (`MSCAL_WITH_APRILGRID=ON`, `tag36h11`) |

> **Follow-up (M5ax):** manual `--aprilgrid-*` geometry flags can now be replaced
> by `--target-config <april_6x6.yaml>`. The target-config path reproduces the
> calibration results below **exactly** (cam_april cam0: fx 456.1, RMS 0.749).
> See [M5ax target-config smoke](euroc_m5ax_aprilgrid_target_config_smoke.md).

No EuRoC images, CSV files, or generated artifacts from `/tmp` are committed. This note
is the **formal post-M5av signoff review** of the real EuRoC AprilGrid intrinsic
calibration pipeline.

Related: [M5au real smoke](euroc_m5au_aprilgrid_real_smoke.md),
[M5av corner-ordering fix](euroc_m5av_aprilgrid_corner_ordering_fix.md),
[AprilGrid detector design](../../aprilgrid_detector_design.md),
[EuRoC adapter design](../../euroc_dataset_adapter_design.md),
[camera intrinsics layer](../../camera_intrinsics_layer.md).

---

## 1. Build configuration

```bash
export VCPKG_ROOT=/home/point001/lemongrass/vcpkg
export CC=gcc-9 CXX=g++-9
cmake --preset headless-ci
cmake --build --preset headless-ci -j$(nproc)
```

| Setting | Value |
|---------|-------|
| Preset | `headless-ci` |
| `MSCAL_WITH_APRILGRID` | ON |
| Detector | `apriltag_aprilgrid` (`tag36h11`) |
| Solver | `opencv_pinhole` / `pinhole` |
| Quality profile | `default` |
| Image size | 752×480 |

Pre/post review regression: headless-ci **50/50**, no-aprilgrid **49/49**,
`check_core_includes --strict` clean, boundary scanner **0 violations**.

---

## 2. Target config summary

| Field | Value |
|-------|-------|
| `target_type` | `aprilgrid` |
| `aprilgrid_tag_rows` | 6 |
| `aprilgrid_tag_cols` | 6 |
| `aprilgrid_tag_size_m` | 0.088 |
| `aprilgrid_tag_spacing` | 0.3 |
| `aprilgrid_tag_family` | `tag36h11` |
| Global corner ids | 0..143 (`tag_id * 4 + corner_k`) |
| Corner map | identity: `corner_k = apriltag p[k]` (M5av) |

Manual CLI flags used (no Kalibr YAML parser yet).

---

## 3. Camera inspect

```bash
mscal-cli inspect-dataset --images <seq>/mav0/<cam> \
  --image-format euroc_camera --sensor-id <id> --out <inspect_out>
```

| Stream | exit | frames | rate (Hz) | timestamp source | status |
|--------|-----:|-------:|----------:|------------------|--------|
| cam_april/cam0 | 0 | 1450 | ~20 | `euroc_data_csv` (ns) | ok |
| cam_april/cam1 | 0 | 1449 | ~20 | `euroc_data_csv` (ns) | ok |
| imu_april/cam0 | 0 | 1439 | ~20 | `euroc_data_csv` (ns) | ok |
| imu_april/cam1 | **2** | **0** | — | — | **dataset gap** |

**imu_april/cam1:** `missing image for CSV row` — 0 PNG files on disk (pre-existing
gap, confirmed M5am/M5au). Not an adapter or detector bug.

Inspect outputs: `diagnostics.yaml` + `artifacts.yaml` (2/2) for passing streams.

---

## 4. AprilGrid detection

```bash
mscal-cli detect-targets-debug --images <seq>/mav0/<cam> \
  --image-format euroc_camera --sensor-id <id> --target aprilgrid \
  --aprilgrid-tag-rows 6 --aprilgrid-tag-cols 6 \
  --aprilgrid-tag-size 0.088 --aprilgrid-tag-spacing 0.3 \
  --aprilgrid-family tag36h11 --detector apriltag_aprilgrid --out <detect_out>
```

| Stream | exit | runtime | total | successful | yield | med tags | min–max tags | 1st succ idx | last succ idx |
|--------|-----:|--------:|------:|-----------:|------:|---------:|-------------:|-------------:|--------------:|
| cam_april/cam0 | 0 | 28 s | 1450 | 378 | **26%** | 5 | 1–16 | 454 | 1263 |
| cam_april/cam1 | 0 | 28 s | 1449 | 422 | **29%** | 5 | 1–16 | 449 | 1261 |
| imu_april/cam0 | 0 | 21 s | 1439 | 1376 | **96%** | 9 | 1–24 | 0 | 1438 |

**Observations validation (all three streams):** schema `mscal.target_observations.v1`,
`target_type: aprilgrid`, config fields valid, int64 timestamps, global ids in
[0,144), no duplicate ids per view, `artifacts.yaml` indexed (3/3).

**Coverage pattern:** `cam_april` successful frames cluster in the middle of the
sequence (indices ~450–1260); board is out of view for ~70% of the stereo
calibration trajectory. `imu_april/cam0` covers nearly the full sequence.

Primary failure mode: `detected 0 tag(s) < min_detected_tags 1`.

---

## 5. Selection (uniform 100 views)

```bash
mscal-cli select-target-observations --observations <detect>/target_observations.yaml \
  --out <sel> --strategy uniform_by_observation_order --max-views 100
```

| Stream | exit | input views | selected | dropped | artifacts |
|--------|-----:|------------:|---------:|--------:|-----------|
| cam_april/cam0 | 0 | 378 | 100 | 278 | 3/3 |
| cam_april/cam1 | 0 | 422 | 100 | 322 | 3/3 |
| imu_april/cam0 | 0 | 1376 | 100 | 1276 | 3/3 |

All streams had ≥100 successful views; selector took a uniform 100-view subset.
`selection_report.yaml` valid; `artifacts.yaml` indexes `target_observations.yaml`
and `selection_report.yaml`.

---

## 6. Calibration (`--profile default`)

```bash
mscal-cli camera-calibrate --observations <sel>/target_observations.yaml \
  --image-width 752 --image-height 480 --sensor-id <id> \
  --solver opencv_pinhole --camera-model pinhole --profile default --out <calib>
```

| Stream | exit | runtime | quality | fx | fy | cx | cy | RMS (px) | reproj max (px) | severe | views | obs |
|--------|-----:|--------:|---------|---:|---:|---:|---:|---------:|----------------:|-------:|------:|----:|
| cam_april/cam0 | **0** | 85 s | **passed** | 456.12 | 454.34 | 364.17 | 255.55 | **0.749** | 1.70 | 0/2208 | 100 | 2208 |
| cam_april/cam1 | **0** | 96 s | **passed** | 453.06 | 451.23 | 377.02 | 262.66 | **0.746** | 1.52 | 0/2216 | 100 | 2216 |
| imu_april/cam0 | **0** | 82 s | **passed** | 450.90 | 450.48 | 357.72 | 240.26 | **0.749** | 1.51 | 0/3704 | 100 | 3704 |

**Reprojection detail (all streams):**

| Stream | RMSE | mean | median | max | residual max |
|--------|-----:|-----:|-------:|----:|-------------:|
| cam_april/cam0 | 0.749 | 0.686 | 0.702 | 1.70 | 1.70 |
| cam_april/cam1 | 0.746 | 0.682 | 0.708 | 1.52 | 1.52 |
| imu_april/cam0 | 0.749 | 0.708 | 0.705 | 1.51 | 1.51 |

**Distortion (radtan k1..k5):**

| Stream | k1 | k2 | k3 | k4 | k5 |
|--------|---:|---:|---:|---:|---:|
| cam_april/cam0 | −0.322 | 0.144 | 2.2e−5 | −1.7e−4 | −0.036 |
| cam_april/cam1 | −0.319 | 0.142 | −5.9e−4 | −1.9e−4 | −0.037 |
| imu_april/cam0 | −0.337 | 0.177 | 9.9e−4 | 1.5e−3 | −0.055 |

**Checkerboard reference (same hardware, M5ao):** cam_april cam0 fx/fy ≈ 461/460,
RMS ≈ 0.56 px. AprilGrid intrinsics are within ~1% of checkerboard reference.

**Calibration artifacts (all streams):** 6/6 present and indexed —
`result.yaml`, `quality.yaml`, `reprojection_report.yaml`,
`reprojection_residuals.yaml`, `calibration_report.md`, `artifacts.yaml`.

---

## 7. Comparison with M5au / M5av

| Stream | M5au RMS | M5au quality | M5aw RMS | M5aw quality | Δ RMS |
|--------|---------:|--------------|---------:|--------------|------:|
| cam_april/cam0 | 44.91 | failed | **0.749** | **passed** | −44.2 px |
| cam_april/cam1 | 43.97 | failed | **0.746** | **passed** | −43.2 px |
| imu_april/cam0 | 34.37 | failed | **0.749** | **passed** | −33.6 px |

M5av established the corner-ordering fix on cam_april/cam0 and imu_april/cam0;
M5aw confirms those results and adds **cam_april/cam1** (not previously measured
post-fix). All three evaluated streams now pass with sub-pixel RMS.

M5au recovered intrinsics were not credible (e.g. imu_april cam0 fx/fy 169/143);
M5aw values (fx/fy ≈ 451/450) match known EuRoC cam0 ground truth.

---

## 8. Stream-level signoff

| Stream | Signoff | Rationale |
|--------|---------|-----------|
| cam_april/cam0 | **usable for calibration** | Detection valid (26% yield); 100-view subset calibrates with quality **passed**, RMS 0.75 px, 0 severe residuals, artifacts complete. Low yield is a trajectory limitation, not a pipeline bug. |
| cam_april/cam1 | **usable for calibration** | Same as cam0; 29% yield; quality **passed**, RMS 0.75 px. |
| imu_april/cam0 | **usable for calibration** | Best detection yield (96%); quality **passed**, RMS 0.75 px, intrinsics match reference. |
| imu_april/cam1 | **blocked by dataset gap** | Inspect exit 2, 0 images; not evaluated. |

---

## 9. Artifact validation

| Stage | Expected | cam_april cam0 | cam_april cam1 | imu_april cam0 |
|-------|----------|:--------------:|:--------------:|:--------------:|
| Inspect | diagnostics + artifacts | 2/2 | 2/2 | 2/2 |
| Detection | summary + observations + artifacts | 3/3 | 3/3 | 3/3 |
| Selection | observations + report + artifacts | 3/3 | 3/3 | 3/3 |
| Calibration | 6 outputs + artifacts | 6/6 | 6/6 | 6/6 |

All `artifacts.yaml` indices verified; no missing or orphan files.

---

## 10. Conclusions

### Is the real EuRoC AprilGrid pipeline usable?

**Yes.** After the M5av corner-ordering fix, the full pipeline — inspect →
detect → select → calibrate — produces credible intrinsics on all evaluated EuRoC
AprilGrid streams with quality **passed** and RMS ≈ 0.75 px.

### Which streams calibrate successfully?

- cam_april/cam0 — **passed**
- cam_april/cam1 — **passed**
- imu_april/cam0 — **passed**
- imu_april/cam1 — not evaluable (dataset gap)

### Did the corner-ordering fix resolve real-data calibration quality?

**Yes, completely.** RMS dropped from 34–45 px (failed) to 0.75 px (passed) on
all three streams. Severe residual counts went from ~90% to **0**. Recovered
intrinsics now match checkerboard reference within ~1%.

### Remaining blockers

| Blocker | Impact | Suggested wave |
|---------|--------|----------------|
| No Kalibr YAML target-config parser | Manual `--aprilgrid-*` flags required | `m5ax-aprilgrid-target-config-parser` |
| Low `cam_april` detection yield (26–29%) | ~70% of frames unusable; calibration still works on available views | `m5ax-aprilgrid-detection-quality-filter` |
| `imu_april/cam1` dataset gap | Stream unavailable | dataset issue, not mscal |
| No GUI AprilGrid overlay | Manual review only | `m5ax-native-gui-aprilgrid-review` |
| No stereo / IMU-camera calibration | Single-camera intrinsics only | future waves |

### Recommended next branch

**`wave/phase1-m5ax-aprilgrid-target-config-parser`** — highest leverage now that
calibration is proven: auto-load `april_6x6.yaml` from EuRoC sequences and
eliminate manual flag entry. Alternatively,
**`wave/phase1-m5ax-aprilgrid-detection-quality-filter`** if improving
`cam_april` workflow yield is the priority.

---

## 11. Regression (this wave)

| Check | Result |
|-------|--------|
| headless-ci ctest | 50/50 passed |
| no-aprilgrid ctest | 49/49 passed |
| `check_core_includes --strict` | 0 violations |
| Production code changes | none (docs only) |
