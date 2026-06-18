# M6i1 — IMU artifact contract audit

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6i1-imu-artifact-contract-audit` |
| Base | `wave/phase1-m6h6-camera-workflow-demo-pass` |
| Status | **Done** — contract doc committed |

Related:
[IMU artifact contract](../../imu_artifact_contract.md),
[M6h6 camera workflow demo pass](m6h6_camera_workflow_demo_pass.md),
[native GUI workbench](../../native_gui_workbench.md),
[calibration workflow design](../../native_gui_calibration_workflow_design.md).

---

## 1. Scope

Audit the current IMU calibration CLI outputs and define the IMU artifact
bundle contract needed for future IMU GUI integration.

This wave answers:
1. What does `imu-calibrate` currently output?
2. What does `imu-allan-debug` currently output?
3. What does `inspect-dataset --imu` currently report?
4. Which files are sufficient for GUI review?
5. Which files are missing for raw six-axis preview?
6. Which files are missing for Allan curve plotting?
7. What should an IMU artifact bundle contain?
8. What should M6i2 and M6i3 consume?

---

## 2. Commands run and fixture paths

All commands used only committed fixtures (no real datasets).

### Fixture path

```text
tests/fixtures/imu_allan/matlab_reference_input.csv
  8192 samples, 100 Hz, 81.91 s duration
  MATLAB-parity reference fixture (gyro + accel synthetic signal)
```

### inspect-dataset --imu

```bash
./build/system-deps/apps/mscal_cli/mscal-cli inspect-dataset \
  --imu tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-format csv \
  --out /tmp/mscal_m6i1_inspect
```

Exit code: 0

### imu-allan-debug

```bash
./build/system-deps/apps/mscal_cli/mscal-cli imu-allan-debug \
  --imu tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-format csv \
  --sensor-id imu0 \
  --out /tmp/mscal_m6i1_imu_allan
```

Exit code: 0

### imu-calibrate

```bash
./build/system-deps/apps/mscal_cli/mscal-cli imu-calibrate \
  --imu tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-format csv \
  --sensor-id imu0 \
  --out /tmp/mscal_m6i1_imu_calib \
  --run-id m6i1_audit \
  --profile default
```

Exit code: 0

---

## 3. Output files observed

### inspect-dataset --imu

```
artifacts.yaml
diagnostics.yaml
```

### imu-allan-debug

```
artifacts.yaml
diagnostics.yaml
allan_curve.csv
allan_noise_summary.yaml    ← YAML format
```

### imu-calibrate

```
artifacts.yaml
result.yaml
quality.yaml
diagnostics.yaml
allan_curve.csv
allan_noise_summary.csv     ← CSV format (different from imu-allan-debug)
```

---

## 4. Key fields confirmed

### artifacts.yaml (imu-calibrate)

```yaml
schema: mscal.artifacts.v1
run_id: m6i1_audit
out_dir: /tmp/mscal_m6i1_imu_calib
named:
  allan_curve: allan_curve.csv
  allan_noise_summary: allan_noise_summary.csv
  diagnostics: diagnostics.yaml
  quality: quality.yaml
  result: result.yaml
```

### diagnostics.yaml

Covers dataset metadata (sample count, rate, duration, gap check, norm stats).
Does NOT include per-axis raw min/max/mean/std for each gyro/accel axis.

### allan_curve.csv columns

```
tau_s, cluster_size_m, effective_sample_count,
gyro_x_adev_rad_per_s, gyro_y_adev_rad_per_s, gyro_z_adev_rad_per_s,
accel_x_adev_m_per_s2, accel_y_adev_m_per_s2, accel_z_adev_m_per_s2
```

82 tau rows for this fixture.

### result.yaml (mscal.imu_noise.v1)

Per-axis noise density, random walk, and bias instability — in raw SI units
and in converted display units. `fit_residual`. `random_walk_ok`,
`bias_instability_ok` booleans. `warnings: []`.

### quality.yaml (mscal.quality_report.v1)

`status: passed`. Per-axis OK flags. `warnings: []`, `rejections: []`.

---

## 5. Current output gaps

| Missing artifact | Impact | Proposed wave |
|-----------------|--------|---------------|
| `calibration_report.md` | No human-readable report tab in GUI | M6i5 |
| `calibration_type` field in `artifacts.yaml` | Bundle type inferred by heuristic | M6i5 |
| `allan_noise_summary` format inconsistency (CSV for imu-calibrate, YAML for imu-allan-debug) | Minor — both readable | M6i5 |
| Per-axis raw stats in `diagnostics.yaml` | M6i2 reads raw file directly instead | deferred |
| `run_log.txt` | CLI stdout not persisted | M6i5 |

---

## 6. Existing GUI IMU support

The Artifact Review mode already supports IMU bundles:

- `gui/workbench/imu_panel.cpp` — reads `result.yaml`, `quality.yaml`, `diagnostics.yaml`
- `gui/workbench/allan_plot.cpp` — parses `allan_curve.csv` for ImPlot series
- `gui/workbench/artifact_bundle_loader.cpp` — detects `ArtifactBundleType::ImuCalibrate`

M6i3 will wire these components into the new IMU Calibration workflow mode
rather than only the generic Artifact Review mode.

---

## 7. Proposed IMU artifact bundle

See `docs/imu_artifact_contract.md` for the full specification.

Summary:
- `artifacts.yaml` — bundle index (add `calibration_type: imu_allan`)
- `result.yaml` — per-axis noise params (already produced)
- `quality.yaml` — gate status (already produced)
- `diagnostics.yaml` — raw data stats (already produced)
- `allan_curve.csv` — tau + 6-axis adev (already produced)
- `allan_noise_summary.yaml` — fit params per axis (format harmonization needed)
- `calibration_report.md` — human-readable report (missing — M6i5)

---

## 8. Sufficiency for M6i2 and M6i3

### M6i2 — IMU raw six-axis preview

The current output is sufficient:
- `diagnostics.yaml` provides the metadata panel
- raw IMU CSV file provides the six-axis time-series data

No new artifacts required.

### M6i3 — IMU Allan curve review panel

The current output is sufficient:
- `allan_curve.csv` provides 6-axis tau/adev for log-log plots
- `result.yaml` provides the noise parameter table
- `quality.yaml` provides gate status

The missing `calibration_report.md` tab will appear empty until M6i5 adds it.

---

## 9. Known limitations of M6i1

- No production code was changed. This is a docs-only wave.
- The `calibration_report.md` gap is identified but not fixed.
- The `allan_noise_summary` format inconsistency is identified but not fixed.
- No real EuRoC IMU dataset was used — only the committed MATLAB reference fixture.

---

## 10. Suggested next wave

| Wave | Goal |
|------|------|
| M6i2 | IMU raw six-axis data preview in the GUI Camera/IMU Calibration mode |
| M6i3 | IMU Allan curve review panel with log-log ImPlot and noise parameter table |
