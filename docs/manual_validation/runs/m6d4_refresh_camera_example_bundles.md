# M6d4 — refresh camera example artifact bundles

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6d4-refresh-camera-example-bundles` |
| Base commit | `a7b6453` (`wave/phase1-m6env1-enforce-developer-environment-baseline`) |
| CLI used | `build/system-deps/apps/mscal_cli/mscal-cli` (system-deps, MSCAL_BUILD_APPS=ON) |
| Status | **Done** — two full six-file bundles committed |

---

## 1. Motivation

Before M6d4 the only committed camera calibration bundle was `camera_calibrate_minimal/`,
a handcrafted legacy sample from M5a that:

- had only 4 of the current 6 solver-run artifacts (missing `reprojection_residuals.yaml`
  and `calibration_report.md`)
- had no `quality_summary` or `gate_results` fields in `quality.yaml`

The GUI quality summary widgets (M6d3) and the artifact bundle loader both handle this
legacy bundle correctly, but there was no committed example demonstrating the full modern
Phase 1 output contract.

---

## 2. Source fixtures

- `tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml`
- `tests/fixtures/target_observations/aprilgrid_synthetic.yaml`

Both are deterministic committed fixtures. No real EuRoC data used.

---

## 3. Generation commands

```bash
CLI=./build/system-deps/apps/mscal_cli/mscal-cli
OUT=/tmp/mscal_examples_refresh/m6d4

$CLI camera-calibrate \
  --observations tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml \
  --image-width 640 --image-height 480 \
  --sensor-id cam0 --solver opencv_pinhole --camera-model pinhole \
  --profile default --out $OUT/camera_checkerboard_synthetic

$CLI camera-calibrate \
  --observations tests/fixtures/target_observations/aprilgrid_synthetic.yaml \
  --image-width 640 --image-height 480 \
  --sensor-id cam0 --solver opencv_pinhole --camera-model pinhole \
  --profile default --out $OUT/camera_aprilgrid_synthetic
```

Both exited 0 with quality status `passed`.

---

## 4. Example directories refreshed / added

- **Added** `examples/artifacts/camera_checkerboard_synthetic/` — full six-file set,
  generated from `checkerboard_calibration_synthetic.yaml`, 8 views, 560 observations,
  RMS ≈ 0 (perfect synthetic), quality `passed`
- **Added** `examples/artifacts/camera_aprilgrid_synthetic/` — full six-file set,
  generated from `aprilgrid_synthetic.yaml`, 9 views, 576 observations, RMS ≈ 0,
  quality `passed`
- **Updated** `examples/artifacts/camera_calibrate_minimal/` — added
  `reprojection_residuals.yaml` (synthetic, consistent with existing quality metrics)
  and `calibration_report.md` (synthetic, consistent with existing result.yaml values);
  updated `artifacts.yaml` to index both new files; `quality.yaml` left unchanged
  (no `quality_summary` — preserves backward-compat test)

---

## 5. Artifact set verification

Each new bundle contains:

- `result.yaml` — intrinsics + solver summary
- `quality.yaml` — quality gates + metrics + `quality_summary` + `gate_results`
- `reprojection_report.yaml` — compact reprojection diagnostics
- `reprojection_residuals.yaml` — per-corner residuals
- `calibration_report.md` — human-readable summary
- `artifacts.yaml` — indexes all five above files

`camera_calibrate_minimal` now contains all six files. Its `quality.yaml` intentionally
omits `quality_summary`/`gate_results` to serve as the backward-compat test case.

---

## 6. File sizes

- `camera_checkerboard_synthetic/` ≈ 188K total; `reprojection_residuals.yaml` ≈ 156K
- `camera_aprilgrid_synthetic/` ≈ 192K total; `reprojection_residuals.yaml` ≈ 160K
- `camera_calibrate_minimal/` ≈ 28K (grew from 16K, synthetic residuals are compact)

The residuals files are large relative to the other artifacts because they contain
per-corner data for all 560/576 corners. This is expected for a complete bundle. The wave
spec explicitly requires `reprojection_residuals.yaml` in each bundle.

---

## 7. Portability checks

```bash
rg "/tmp|/home/|DATASET_ROOT|point001|point-3050|lemongrass/datasets" examples/artifacts
```

Result: **no machine-specific paths found** in any committed artifact.

The `out_dir` fields in generated `artifacts.yaml` were patched from `/tmp/...` to
relative `examples/artifacts/<bundle>/` paths before committing.

Frame paths in residuals/reports use fixture-internal paths (`/fixtures/synthetic/...`)
which are acceptable.

---

## 8. Validation

```bash
# Build with apps enabled (libcli11-dev was previously cached as OFF)
cmake --preset system-deps -DMSCAL_BUILD_APPS=ON
cmake --build --preset system-deps

# Narrow: new e2e test
python3 tests/e2e/e2e_camera_example_artifacts.py
# → [pass] e2e_camera_example_artifacts

# Full system-deps suite
bash scripts/build_and_test.sh system-deps
```

Full suite: **45/45 passed** (44 pre-existing + 1 new `e2e_camera_example_artifacts`).

---

## 9. Known limitations

- `reprojection_residuals.yaml` files are ~156–160KB; this is the natural full-resolution
  output from the synthetic fixture. A future wave could add a smaller "slim" residuals
  variant for embedded demos.
- The new bundles have RMS ≈ 0 (perfect synthetic data), so they are not representative
  of real-world reprojection error magnitudes. For realistic examples, use EuRoC smoke
  outputs (not committed; documented in `euroc_m6e2_camera_config_smoke.md`).
- `camera_calibrate_minimal` remains a legacy handcrafted sample with synthetic metric
  values (1280×720, fx≈578, 6 views). It does not correspond to any real fixture run.
- `build_and_test.sh system-deps` requires `-DMSCAL_BUILD_APPS=ON` on machines where
  libcli11-dev was previously not installed (CMake cache may retain MSCAL_BUILD_APPS=OFF).

---

## 10. Suggested next fast-track wave

- **M7a1** — stereo / multi-camera calibration design (next calibration expansion)
- **M6d5** — native GUI integration smoke with new example bundles (load
  `camera_checkerboard_synthetic` in GUI, verify quality summary panel, residual panel)
