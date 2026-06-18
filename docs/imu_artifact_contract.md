# IMU artifact contract

## 1. Purpose

This document defines the IMU artifact bundle — the output and review package
produced by `imu-calibrate` — and specifies what each future IMU GUI panel
should consume.

The camera artifact bundle (`mscal.artifacts.v1` with six camera files) is
already stable. The IMU bundle uses the same `artifacts.yaml` index mechanism
but carries IMU-specific files. The two bundles are separate; they are not
merged into one schema prematurely.

The artifact bundle is the **output and review format**, not the workflow
entry point. The workflow entry point is the raw IMU dataset (CSV or EuRoC
format). Artifact review loads a completed bundle from disk.

---

## 2. Current IMU CLI output audit

### 2.1 `inspect-dataset --imu`

```bash
mscal-cli inspect-dataset \
  --imu tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-format csv \
  --out /tmp/inspect_out
```

Exit code: **0** on success.

Files produced:

| File | Schema |
|------|--------|
| `artifacts.yaml` | `mscal.artifacts.v1` |
| `diagnostics.yaml` | `mscal.diagnostics.v1` |

`artifacts.yaml` indexes:
- `diagnostics` → `diagnostics.yaml`

`diagnostics.yaml` key fields:
- `has_imu: true`
- `imu.sample_count`, `duration_s`, `sample_rate_hz`, `median_dt_s`
- `imu.max_gap_s`, `gap_threshold_s`, `gap_count`
- `imu.timestamp_monotonic`, `non_monotonic_count`, `duplicate_timestamp_count`
- `imu.inferred_time_unit`
- `imu.gyro_norm_min/mean/max/std` — norm statistics only, no per-axis raw preview
- `imu.accel_norm_min/mean/max/std` — norm statistics only
- `imu.static_segment_count`
- `imu.warnings`, `rejection_reasons`

Not produced:
- per-axis raw min/max/mean/std (only norm)
- calibration report
- quality gate

### 2.2 `imu-allan-debug`

```bash
mscal-cli imu-allan-debug \
  --imu tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-format csv \
  --sensor-id imu0 \
  --out /tmp/allan_out
```

Exit code: **0** on success.

Files produced:

| File | Schema |
|------|--------|
| `artifacts.yaml` | `mscal.artifacts.v1` |
| `diagnostics.yaml` | `mscal.diagnostics.v1` |
| `allan_curve.csv` | CSV (no schema header) |
| `allan_noise_summary.yaml` | `mscal.imu_allan_noise.v1` |

`artifacts.yaml` indexes:
- `allan_curve` → `allan_curve.csv`
- `allan_noise_summary` → `allan_noise_summary.yaml`
- `diagnostics` → `diagnostics.yaml`

`allan_curve.csv` columns:
```
tau_s, cluster_size_m, effective_sample_count,
gyro_x_adev_rad_per_s, gyro_y_adev_rad_per_s, gyro_z_adev_rad_per_s,
accel_x_adev_m_per_s2, accel_y_adev_m_per_s2, accel_z_adev_m_per_s2
```

`allan_noise_summary.yaml` (schema: `mscal.imu_allan_noise.v1`):
- per-axis N (noise density), K (rate random walk), B (bias instability)
  in both raw SI units (`N_unit_raw`, etc.) and converted display units
  (`N_converted`, `K_converted`, `B_converted`)
- `fit_ok: { N, K, B }` per axis
- `warnings`

Not produced: quality gate, result.yaml, calibration_report.md.

### 2.3 `imu-calibrate`

```bash
mscal-cli imu-calibrate \
  --imu tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-format csv \
  --sensor-id imu0 \
  --out /tmp/calib_out \
  --run-id m6i1_audit \
  --profile default
```

Exit code: **0** on success.

Files produced:

| File | Schema |
|------|--------|
| `artifacts.yaml` | `mscal.artifacts.v1` |
| `result.yaml` | `mscal.imu_noise.v1` |
| `quality.yaml` | `mscal.quality_report.v1` |
| `diagnostics.yaml` | `mscal.diagnostics.v1` |
| `allan_curve.csv` | CSV (same columns as imu-allan-debug) |
| `allan_noise_summary.csv` | CSV (different from imu-allan-debug's `.yaml`) |

`artifacts.yaml` indexes:
- `result` → `result.yaml`
- `quality` → `quality.yaml`
- `diagnostics` → `diagnostics.yaml`
- `allan_curve` → `allan_curve.csv`
- `allan_noise_summary` → `allan_noise_summary.csv`

`result.yaml` (schema: `mscal.imu_noise.v1`) per-axis fields:
- `noise_density` (raw SI), `noise_density_converted` (display unit)
- `random_walk` (raw), `random_walk_converted`
- `bias_instability` (raw), `bias_instability_converted`
- `bias_instability_tau_s`
- `fit_residual`
- `random_walk_ok`, `rate_random_walk_ok`, `bias_instability_ok`
- `warnings: []`

`quality.yaml` (schema: `mscal.quality_report.v1`):
- `status: passed | passed_with_warnings | failed`
- `profile` (e.g., `default`, `relaxed`)
- `metrics` — sample_count, duration_s, sample_rate_hz, gap_count,
  per-axis random_walk_ok, etc.
- `warnings: []`, `rejections: []`

Not produced:
- `calibration_report.md` — human-readable report (present in camera bundle, absent in IMU)
- `run_log.txt` — not written to disk
- `calibration_type` field in `artifacts.yaml`

### 2.4 Format inconsistency noted

`imu-calibrate` writes `allan_noise_summary.csv` (CSV format).
`imu-allan-debug` writes `allan_noise_summary.yaml` (YAML format, `mscal.imu_allan_noise.v1`).

These contain the same data but in different formats. Resolving this
inconsistency is out of scope for M6i1 (docs-only wave). The artifact
bundle contract proposes YAML for the production artifact.

---

## 3. Proposed IMU artifact bundle layout

Target layout after M6i5 (artifact bundle writer):

```text
imu_calibration_output/
├── artifacts.yaml          # bundle index (mscal.imu_artifacts.v1)
├── result.yaml             # per-axis noise params (mscal.imu_noise.v1) — already produced
├── quality.yaml            # quality gate (mscal.quality_report.v1) — already produced
├── diagnostics.yaml        # raw data stats (mscal.diagnostics.v1) — already produced
├── allan_curve.csv         # tau + 6-axis adev (CSV) — already produced
├── allan_noise_summary.yaml # fit params per axis (mscal.imu_allan_noise.v1) — format fix needed
└── calibration_report.md   # human-readable report — MISSING, needed for M6i3+
```

Current `imu-calibrate` already produces 6 of these 7 files.
The only gap is `calibration_report.md`.
The `allan_noise_summary` format (CSV vs YAML) needs harmonization.

---

## 4. `artifacts.yaml` role

Current schema: `mscal.artifacts.v1` (shared with camera).

Proposed future extension (non-breaking, additive):

```yaml
schema: mscal.artifacts.v1
calibration_type: imu_allan      # currently absent — proposed addition
run_id: <run_id>
out_dir: <output_path>
named:
  result: result.yaml
  quality: quality.yaml
  diagnostics: diagnostics.yaml
  allan_curve: allan_curve.csv
  allan_noise_summary: allan_noise_summary.yaml
  report: calibration_report.md  # once M6i5 adds it
```

`calibration_type: imu_allan` disambiguates from `camera_intrinsics` in the
artifact bundle loader without introducing a separate schema version.

Do not implement schema changes in M6i1. This is a proposal for M6i5.

---

## 5. `result.yaml` — current and proposed

Current schema: `mscal.imu_noise.v1`.

Key fields already present per axis (gyro x/y/z, accel x/y/z):

| Field | Unit |
|-------|------|
| `noise_density` | rad/s/√Hz (gyro), m/s²/√Hz (accel) |
| `noise_density_converted` | deg/√h (gyro), m/s/√h (accel) |
| `random_walk` | rad/s²/√Hz (gyro), m/s²·√s (accel) |
| `random_walk_converted` | display units |
| `bias_instability` | rad/s (gyro), m/s² (accel) |
| `bias_instability_converted` | deg/h (gyro), mGal (accel) |
| `bias_instability_tau_s` | s |
| `fit_residual` | dimensionless |
| `random_walk_ok`, `bias_instability_ok` | bool |

Top-level:
- `sensor.id`, `sensor.kind: imu`
- `sample_rate_hz`, `duration_s`, `sample_count`
- `allan.method`, `allan.integrated_signal`

The schema is sufficient for GUI display. No changes needed for M6i2/M6i3.

---

## 6. `allan_curves.yaml` / `allan_curve.csv` — current and GUI requirements

The GUI (M6i3) needs for each of 6 axes:
- `tau_s` array
- Allan deviation array
- axis identity: gyro x, gyro y, gyro z, accel x, accel y, accel z
- units: tau in seconds, adev in rad/s (gyro) or m/s² (accel)

Current `allan_curve.csv` columns already provide this:

```
tau_s, cluster_size_m, effective_sample_count,
gyro_x_adev_rad_per_s, gyro_y_adev_rad_per_s, gyro_z_adev_rad_per_s,
accel_x_adev_m_per_s2, accel_y_adev_m_per_s2, accel_z_adev_m_per_s2
```

The existing `allan_plot.cpp` helper (`gui/workbench/`) already parses this
CSV format and builds ImPlot-compatible series.

No schema changes are needed for M6i3. The GUI reads `allan_curve.csv`
directly from the loaded artifact bundle.

Optional future enhancement: export `allan_curve.yaml` for easier parsing
and inline unit metadata. Not required for M6i3.

---

## 7. `diagnostics.yaml` as raw summary — current and M6i2 requirements

The M6i2 GUI needs for raw data preview:
- input path and format
- sample_count, duration_s, sample_rate_hz
- gap detection results
- timestamp_monotonic
- axis-level statistics (min/max/mean per gyro/accel axis)

Current `diagnostics.yaml` provides:
- ✓ input_path, sample_count, duration_s, sample_rate_hz, median_dt_s
- ✓ gap_count, max_gap_s, timestamp_monotonic, non_monotonic_count
- ✓ gyro_norm_min/mean/max/std (norm only, not per-axis)
- ✓ accel_norm_min/mean/max/std (norm only)
- ✗ per-axis raw min/max/mean/std for gyro x/y/z and accel x/y/z — absent

For M6i2, the GUI should read the **original raw IMU file** for the six-axis
time-series preview (the file is small enough for the committed fixtures). The
`diagnostics.yaml` covers the metadata panel. No separate `raw_summary.yaml`
is needed for the initial M6i2 implementation.

If raw datasets are too large for in-memory GUI preview, M6i2 can add a
decimated preview artifact later.

---

## 8. `quality.yaml` — current and proposal

Current schema: `mscal.quality_report.v1`.

Fields already present:
- `status: passed | passed_with_warnings | failed`
- `profile` — which quality profile was applied
- `metrics` — sample_count, duration_s, sample_rate_hz, gap_count,
  per-axis random_walk_ok, etc.
- `warnings`, `rejections`

The M6i3 GUI reads `quality.yaml` to show gate status per axis.
No schema changes are needed.

---

## 9. `calibration_report.md` — gap

The camera artifact bundle includes `calibration_report.md` (human-readable).
The IMU bundle currently has no equivalent.

A `calibration_report.md` for the IMU bundle should include:
- sensor ID, run ID, date
- input dataset path and format
- sample count, duration, sample rate
- per-axis noise parameters table (noise density, random walk, bias instability)
  in both raw SI and display units
- quality gate status per axis
- warnings

This is the primary gap between the camera and IMU artifact bundles.

Implementation in M6i5 (artifact bundle writer wave):
- add a report writer to `calibration/imu_calibration/src/imu_artifact_writers.cpp`
- index as `report: calibration_report.md` in `artifacts.yaml`

---

## 10. GUI consumption plan

### M6i2 — IMU raw six-axis preview

Reads:
- raw IMU CSV / EuRoC `data.csv` (six-axis time series for line plots)
- `diagnostics.yaml` (metadata panel: sample count, rate, gaps, units)

Does NOT require any new artifact files.

### M6i3 — IMU Allan curve review panel

Reads:
- `allan_curve.csv` — 6-axis tau/adev arrays for ImPlot log-log curves
- `result.yaml` — per-axis N/K/B noise parameters table
- `quality.yaml` — gate status per axis
- `calibration_report.md` — (once available, after M6i5)

The existing `allan_plot.cpp` and `imu_panel.cpp` in `gui/workbench/` already
parse `allan_curve.csv` and `result.yaml` in the Artifact Review mode. M6i3
will wire these into the new IMU workflow panel.

### M6i4 — IMU calibration execution hook

Runs:
- `imu-calibrate` CLI with chosen data source, sensor-id, profile, output dir
- on exit 0: auto-load generated artifact bundle into Artifact Review
- on exit 3 (quality-gate failure) + `artifacts.yaml` present: same auto-load
- capture stdout/stderr, show command line and exit code in GUI

Mirrors the camera calibration run (M6h5 pattern).

### M6i5 — IMU artifact bundle writer

Adds:
- `calibration_report.md` writer to `imu_artifact_writers.cpp`
- `calibration_type: imu_allan` field to `artifacts.yaml`
- harmonize `allan_noise_summary` format to YAML across both CLI commands

---

## 11. Gaps requiring follow-up work

| Gap | Severity | Wave |
|-----|----------|------|
| `calibration_report.md` missing | Medium — GUI report tab shows nothing | M6i5 |
| `calibration_type` absent from `artifacts.yaml` | Low — bundle loader uses heuristic | M6i5 |
| `allan_noise_summary` format inconsistency (CSV vs YAML) | Low — both work for current viewers | M6i5 |
| Per-axis raw min/max/mean/std absent from `diagnostics.yaml` | Low — norm stats available | M6i2 |
| No `run_log.txt` | Low — stdout/stderr captured in GUI only | M6i5 |

The existing `result.yaml`, `quality.yaml`, `diagnostics.yaml`, and
`allan_curve.csv` are sufficient for M6i2 and M6i3. No production code
changes are required for those waves to begin.

---

## 12. Proposed implementation waves

| Wave | Title | Scope |
|------|-------|-------|
| **M6i1** | IMU artifact contract audit | **Done** — this document |
| **M6i2** | IMU raw six-axis preview | **Done** — load IMU CSV, plot gyro/accel x/y/z time series with ImPlot, dataset diagnostics panel |
| **M6i3** | IMU Allan curve review panel | **Done** — log-log ImPlot gyro/accel curves, noise summary table (CSV + YAML), smoke coverage |
| **M6i4** | IMU calibration execution hook | **Done** — run imu-calibrate from GUI, create output dir, capture stdout/stderr, auto-load Allan artifacts into M6i3 panel |
| **M6i5** | IMU artifact bundle writer | **Done** — add `calibration_report.md`, add `allan_noise_summary.yaml` to imu-calibrate output, add `calibration_type: imu_allan` to artifacts.yaml |
| **M6j1** | Unified Camera + IMU dashboard | **Done** — Reports / Export panel, `UnifiedArtifactSummary`, manifest YAML + Markdown export |
