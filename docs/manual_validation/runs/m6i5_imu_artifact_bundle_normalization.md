# M6i5 — IMU Artifact Bundle Normalization

## Branch / commit

Branch: `wave/phase1-m6i5-imu-artifact-bundle-normalization`

Commit: TBD (see git log)

## Scope

New types / fields: `calibration_type`, `sensor_id` added to `ArtifactIndex`
in `core/include/mscal/reports/artifact_index.hpp`.

Addresses three gaps identified in M6i1:

1. `calibration_type` was absent from `artifacts.yaml` — loaders used heuristics.
2. `calibration_report.md` was missing.
3. `allan_noise_summary` format was inconsistent: `imu-calibrate` wrote CSV only;
   `imu-allan-debug` wrote YAML only.

## Files added to IMU bundle (imu-calibrate)

After M6i5, `imu-calibrate` writes:

| File | Status |
|------|--------|
| `result.yaml` | Unchanged |
| `quality.yaml` | Unchanged |
| `diagnostics.yaml` | Unchanged |
| `allan_curve.csv` | Unchanged |
| `allan_noise_summary.csv` | Unchanged (backward compatibility) |
| `allan_noise_summary.yaml` | **New** |
| `calibration_report.md` | **New** |
| `artifacts.yaml` | Updated: adds `calibration_type`, `sensor_id` |

## artifacts.yaml calibration_type behavior

Both `imu-calibrate` and `imu-allan-debug` now write:

```yaml
schema: mscal.artifacts.v1
calibration_type: imu_allan
sensor_id: imu0
run_id: ...
```

The `calibration_type` field is read back by `load_artifact_index_from_string`.
Existing readers that ignore unknown fields are not affected.

## allan_noise_summary CSV/YAML behavior

- `imu-calibrate` still writes `allan_noise_summary.csv` (unchanged content).
- `imu-calibrate` now also writes `allan_noise_summary.yaml` in the same
  format as `imu-allan-debug` (`N_raw`, `K_raw`, `B_raw`, `N_unit_raw`, etc.).
- The GUI Allan loader (`imu_allan_curve_preview.cpp`) currently prefers CSV
  when both files are present. This is unchanged and documented.
- Numerical values are identical between CSV and YAML.

## calibration_report.md behavior

The report is a concise Markdown file with:

- `# IMU Allan Calibration Report` header
- Metadata table: `sensor_id`, `run_id`, `input`, `sample_count`,
  `sample_rate_hz`, `duration_s`, `quality`
- Output files list
- Noise summary table (parameter / axis / raw value / converted value / units)
- Warnings (if any)
- Note pointing to `allan_curve.csv` and `allan_noise_summary.yaml`

## Compatibility notes

- All existing output files are preserved unchanged.
- `allan_noise_summary.csv` column names are not changed.
- The `ArtifactIndex` struct has two new fields (`calibration_type`, `sensor_id`);
  they default to empty string so existing camera artifact writers are unaffected.
- The `save_artifact_index_to_string` only emits these fields when non-empty.
- `imu-allan-debug` now has `calibration_type: imu_allan` in its `artifacts.yaml`
  (previously omitted). Schema field (`mscal.artifacts.v1`) still not set by
  `imu-allan-debug` — this is pre-existing behavior not changed here.

## Smoke / manual validation

### imu-calibrate bundle check

```bash
./build/system-deps/apps/mscal_cli/mscal-cli imu-calibrate \
  --imu tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-format auto --sensor-id imu0 \
  --out /tmp/mscal_m6i5_manual --run-id m6i5_manual --profile default

find /tmp/mscal_m6i5_manual -maxdepth 1 -type f | sort
cat /tmp/mscal_m6i5_manual/artifacts.yaml
```

Expected `artifacts.yaml`:
```yaml
schema: mscal.artifacts.v1
calibration_type: imu_allan
sensor_id: imu0
run_id: m6i5_manual
...
named:
  allan_noise_summary: allan_noise_summary.csv
  allan_noise_summary_yaml: allan_noise_summary.yaml
  calibration_report: calibration_report.md
  ...
```

### GUI Allan smoke

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --imu-allan-artifact-dir /tmp/mscal_m6i5_manual \
  --smoke-exit-after-imu-allan-load
```

Expected: `smoke-exit-after-imu-allan-load: ok (rows=82 tau=[0.0100,40.9600]s noise_summary=18)`

## Known limitations

- No full schema migration tool — older artifact bundles without `calibration_type`
  still load correctly; no backfill is performed.
- No camera + IMU unified dashboard yet (M6j1).
- No async GUI execution — imu-calibrate hook is synchronous (M6i4).
- No live IMU stream.
- No IMU-camera calibration.
- `imu-allan-debug` `artifacts.yaml` still lacks `schema: mscal.artifacts.v1`
  (pre-existing behavior, not changed here to avoid scope creep).
- GUI Allan loader still prefers CSV when both summary files are present
  (current behavior preserved).
