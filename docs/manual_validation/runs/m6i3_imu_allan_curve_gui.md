# M6i3 — IMU Allan curve GUI

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6i3-imu-allan-curve-gui` |
| Base | `wave/phase1-m6i2-imu-raw-six-axis-preview` |
| Status | **Done** — Allan curve review committed |

Related:
[M6i2 raw preview](m6i2_imu_raw_six_axis_preview.md),
[M6i1 artifact contract](m6i1_imu_artifact_contract_audit.md),
[IMU artifact contract](../../imu_artifact_contract.md),
[native GUI workbench](../../native_gui_workbench.md),
[calibration workflow design](../../native_gui_calibration_workflow_design.md).

---

## 1. Scope

Add Allan deviation curve review to the native GUI IMU Calibration panel.
After M6i3, the IMU Calibration mode shows:

1. IMU Data Source (load raw CSV — M6i2)
2. Dataset Summary (row count, rate, gaps — M6i2)
3. Raw Six-Axis Preview (gyro/accel ImPlot — M6i2)
4. **Allan Curve Review** (artifact dir, load, log-log plots — M6i3)
5. **Gyroscope Allan Deviation** (log-log ImPlot — M6i3)
6. **Accelerometer Allan Deviation** (log-log ImPlot — M6i3)
7. **Noise Summary** (noise density / random walk / bias instability table — M6i3)

New types:

| Type | File |
|------|------|
| `ImuAllanCurveSample` | `gui/workbench/imu_allan_curve_preview.hpp` |
| `ImuNoiseSummaryValue` | `gui/workbench/imu_allan_curve_preview.hpp` |
| `ImuAllanCurvePreviewState` | `gui/workbench/imu_allan_curve_preview.hpp` |
| `ImuAllanSmokeResult` | `gui/workbench/imu_allan_curve_preview.hpp` |

New public API: `draw_imu_allan_curve_preview_panel()`, `smoke_load_imu_allan()`.

---

## 2. Allan artifact inputs

| Source | Files read |
|--------|-----------|
| `imu-calibrate` output | `allan_curve.csv` + `allan_noise_summary.csv` |
| `imu-allan-debug` output | `allan_curve.csv` + `allan_noise_summary.yaml` |

The user enters an **artifact directory**; sub-paths are auto-filled:
- `<dir>/allan_curve.csv`
- `<dir>/allan_noise_summary.csv` (preferred, checked first)
- `<dir>/allan_noise_summary.yaml` (fallback if CSV not found)

Both sub-paths can be overridden via editable text fields.

---

## 3. allan_curve.csv format

Columns:
```
tau_s, cluster_size_m, effective_sample_count,
gyro_x_adev_rad_per_s, gyro_y_adev_rad_per_s, gyro_z_adev_rad_per_s,
accel_x_adev_m_per_s2, accel_y_adev_m_per_s2, accel_z_adev_m_per_s2
```

Rows with `tau_s ≤ 0` or non-finite `tau_s` are skipped.  All adev columns
are stored as-is in `ImuAllanCurveSample`; NaN values are skipped by ImPlot
during log-log rendering.

---

## 4. Supported noise summary formats

### `allan_noise_summary.csv` (from `imu-calibrate`)

Key columns consumed:

| CSV column | Display label |
|-----------|---------------|
| `random_walk` | noise density |
| `rate_random_walk` | random walk |
| `bias_instability` | bias instability |

Note: the CSV column naming follows the project's internal convention
where "random_walk" holds the N parameter (noise density / ARW).

### `allan_noise_summary.yaml` (from `imu-allan-debug`)

Key fields consumed per axis (`gyro_x`, `gyro_y`, `gyro_z`, `accel_x`, `accel_y`, `accel_z`):

| YAML field | Display label | Unit field |
|-----------|---------------|-----------|
| `N_raw` | noise density | `N_unit_raw` |
| `K_raw` | random walk | `K_unit_raw` |
| `B_raw` | bias instability | `B_unit_raw` |

---

## 5. Plot behavior

**Gyroscope Allan Deviation** — ImPlot log-log, 220 px height:
- x-axis: tau (s), Log10 scale
- y-axis: rad/s, Log10 scale
- Line series: `gyro x`, `gyro y`, `gyro z`

**Accelerometer Allan Deviation** — ImPlot log-log, 220 px height:
- x-axis: tau (s), Log10 scale
- y-axis: m/s², Log10 scale
- Line series: `accel x`, `accel y`, `accel z`

Plot data is cached in static vectors; cache is invalidated on row-count change.

---

## 6. Noise summary table

Four columns: **parameter**, **axis**, **value**, **unit**.

Row count: 6 axes × 3 parameters = **18 rows** for a complete calibration output.

Missing summary (file not found, parse failure): warned in the UI;
curve plots still shown.

---

## 7. Smoke commands

```bash
# Generate calibration artifacts.
./build/system-deps/apps/mscal_cli/mscal-cli imu-calibrate \
  --imu tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-format auto --sensor-id imu0 \
  --out /tmp/mscal_m6i3_smoke --run-id m6i3 --profile default

# GUI smoke: loads allan_curve.csv and allan_noise_summary.csv.
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --imu-allan-artifact-dir /tmp/mscal_m6i3_smoke \
  --smoke-exit-after-imu-allan-load
```

Result:
```
smoke-exit-after-imu-allan-load: ok (rows=82 tau=[0.0100,40.9600]s noise_summary=18)
```

Also tested with `imu-allan-debug` output (YAML noise summary):
```bash
./build/system-deps/apps/mscal_cli/mscal-cli imu-allan-debug \
  --imu tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-format auto --sensor-id imu0 \
  --out /tmp/mscal_m6i3_debug

./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --imu-allan-artifact-dir /tmp/mscal_m6i3_debug \
  --smoke-exit-after-imu-allan-load
```

Result:
```
smoke-exit-after-imu-allan-load: ok (rows=82 tau=[0.0100,40.9600]s noise_summary=18)
```

Both exit 0 — PASS.

---

## 8. Manual GUI validation

Interactive visual validation requires X11 or Xvfb with OpenGL.
This host uses SSH without OpenGL-capable X forwarding.

Manual GUI validation was not performed.

---

## 9. Known limitations

- **GUI does not run `imu-calibrate`** — execution hook is M6i4.
- **No report generation** — `calibration_report.md` is M6i5.
- **No artifact schema normalization** — `allan_noise_summary` CSV/YAML
  inconsistency remains; the GUI reads both formats read-only.
- **Log-log plot caching** — display data is not refreshed if the same
  number of rows are loaded from a different file. Reload clears state.
- **No fit-region overlay** — noise parameter fit regions on the log-log
  plot are not drawn (requires fit index data from result.yaml — M6i4+).
- **No live IMU stream** — all data sources are file-based.
- **No session persistence** — loaded state is in-memory only.
- **No result.yaml or quality.yaml display** — the calibration noise
  parameters from `result.yaml` (converted units) are not shown yet.

---

## 10. Suggested next wave

| Wave | Goal |
|------|------|
| M6i4 | IMU calibration execution hook — run `imu-calibrate` from GUI, auto-load artifacts |
| M6i5 | IMU artifact bundle writer — `calibration_report.md`, format harmonization |
