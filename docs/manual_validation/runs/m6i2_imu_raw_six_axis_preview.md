# M6i2 — IMU raw six-axis preview

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6i2-imu-raw-six-axis-preview` |
| Base | `wave/phase1-m6i1-imu-artifact-contract-audit` |
| Status | **Done** — IMU raw preview committed |

Related:
[M6i1 artifact contract](m6i1_imu_artifact_contract_audit.md),
[IMU artifact contract](../../imu_artifact_contract.md),
[native GUI workbench](../../native_gui_workbench.md),
[calibration workflow design](../../native_gui_calibration_workflow_design.md).

---

## 1. Scope

Replace the IMU Calibration placeholder panel with the first real IMU
workflow panel.  The user can now:

1. Enter a path to an IMU CSV file.
2. Click **Load IMU Data**.
3. View dataset diagnostics (row count, duration, sample rate, gaps, etc.).
4. Inspect gyro x/y/z and accel x/y/z time series in ImPlot log plots.

New types:

| Type | File |
|------|------|
| `ImuDataSourceConfig` | `gui/workbench/imu_raw_preview.hpp` |
| `ImuSamplePreview` | `gui/workbench/imu_raw_preview.hpp` |
| `ImuRawPreviewState` | `gui/workbench/imu_raw_preview.hpp` |
| `ImuLoadSmokeResult` | `gui/workbench/imu_raw_preview.hpp` |

New public API: `draw_imu_raw_preview_panel()`, `smoke_load_imu()`.

---

## 2. Data source type supported

Only CSV format via `mscal::adapters::imu_csv::load_imu_csv()`.  The format
field accepts `"auto"` or `"csv"`.

Supported column aliases (handled by existing CSV adapter):
- timestamp: `t`, `timestamp`, `time`, `time_s`, `timestamp_ns`
- gyro x: `wx`, `gyro_x`
- gyro y: `wy`, `gyro_y`
- gyro z: `wz`, `gyro_z`
- accel x: `ax`, `accel_x`
- accel y: `ay`, `accel_y`
- accel z: `az`, `accel_z`

---

## 3. Fixture used

```text
tests/fixtures/imu_allan/matlab_reference_input.csv
  8192 rows, 100 Hz, 81.91 s, gyro + accel synthetic signal
```

---

## 4. Dataset summary fields shown

| Field | Source |
|-------|--------|
| `row_count` | `ImuDiagnostics.sample_count` |
| Start / end time | computed from first/last sample timestamp |
| `duration_s` | `ImuDiagnostics.duration_s` |
| `sample_rate_hz` | `ImuDiagnostics.sample_rate_hz` |
| `median_dt_s` | `ImuDiagnostics.median_dt_s` |
| Timestamps monotonic | `ImuDiagnostics.timestamp_monotonic` |
| `gap_count` | `ImuDiagnostics.gap_count` (threshold: 3 × median_dt) |
| `duplicate_timestamp_count` | `ImuDiagnostics.duplicate_timestamp_count` |
| `nonfinite_sample_count` | counted during sample conversion |
| Gyro unit | `"rad/s"` (canonical SI) |
| Accel unit | `"m/s²"` (canonical SI) |

---

## 5. Raw Six-Axis Preview — plot design

Two ImPlot subplots, each 130 px tall:

- **Gyroscope (x/y/z)** — line series `gyro x`, `gyro y`, `gyro z`
  (rad/s vs time in seconds, relative to first sample)
- **Accelerometer (x/y/z)** — line series `accel x`, `accel y`, `accel z`
  (m/s² vs time in seconds)

---

## 6. Downsampling behavior

If `samples.size() > 8000`: `display_samples` is built by striding through
the full sample array.  `display_samples` contains at most 8000 points.

The `samples` vector retains the full dataset for future use (e.g.,
Allan variance computation in M6i3).

A note is shown in the UI when downsampling is active.

---

## 7. Smoke command and result

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --imu-data-source tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-data-source-format auto \
  --smoke-exit-after-imu-load
```

Result:
```
smoke-exit-after-imu-load: ok (rows=8192 duration=81.910s rate=100.0Hz gaps=0 dup=0 nonfinite=0)
```

exit 0 — PASS

---

## 8. Manual GUI validation

Interactive visual validation requires X11 or Xvfb with OpenGL.
This host uses SSH without OpenGL-capable X forwarding.

Manual GUI validation was not performed.

---

## 9. Known limitations

- **CSV only** — EuRoC IMU (`data.csv`) and custom CSV formats are supported
  via the existing adapter aliases; no binary or vendor-specific IMU formats.
- **No Allan curve plot** — Allan deviation curve GUI is M6i3.
- **No imu-calibrate execution** — running `imu-calibrate` from the GUI is M6i4.
- **No IMU artifact bundle writer change** — `calibration_report.md` and
  `allan_noise_summary` format harmonization are M6i5.
- **No live IMU stream** — all data sources are file-based.
- **No session persistence** — loaded path and state are in-memory only.
- **Plot interaction** — ImPlot default interaction (pan/zoom) is active
  but no legend toggle or axis locking is implemented.
- **Gap threshold** — fixed at 3 × median_dt for display; the CLI uses
  5 × median_dt by default.

---

## 10. Suggested next wave

| Wave | Goal |
|------|------|
| M6i3 | IMU Allan curve review panel — load `allan_curve.csv`, log-log ImPlot, noise parameter table |
| M6i4 | IMU calibration execution hook — run `imu-calibrate` from GUI, auto-load artifacts |
