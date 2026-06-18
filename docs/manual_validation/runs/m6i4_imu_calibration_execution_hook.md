# M6i4 — IMU Calibration Execution Hook

## Branch / commit

Branch: `wave/phase1-m6i4-imu-calibration-execution-hook`

Commit: TBD (see git log)

## Scope

New types: `ImuCalibrationExecutionState`, `ImuCalibrationRunStatus`,
`ImuCalibrateSmokeResult` in `gui/workbench/imu_calibration_execution.hpp`.

Adds a synchronous imu-calibrate execution hook to the native GUI IMU
Calibration workflow. After loading an IMU CSV and previewing raw data
(M6i2), the user can run imu-calibrate directly from the GUI, inspect
command line / stdout / stderr, and have the generated Allan artifacts
auto-loaded into the M6i3 Allan curve review panel.

## New UI fields (IMU Calibration Run section)

- IMU Input Path — editable text, full path to the IMU CSV
- Format — `auto` or `csv` (default: `auto`)
- Sensor ID — default `imu0`
- Output Dir — where imu-calibrate writes artifacts
- Run ID — default `gui_imu_calibration`
- Profile — default `default`
- Auto-load Allan artifacts checkbox — auto-loads into M6i3 panel on success
- Command preview — full shell-quoted command shown before execution
- `Run IMU Calibration` button — disabled until Input Path + Output Dir filled
- Status / exit code display
- Collapsible stdout/stderr block (`stdout_text` / `stderr_text`)
- Generated artifact directory path

## imu-calibrate command construction

```bash
mscal-cli imu-calibrate \
  --imu <shell-quoted imu_input_path> \
  --imu-format <imu_format> \
  --sensor-id <sensor_id> \
  --out <shell-quoted output_dir> \
  --run-id <run_id> \
  --profile <profile>
```

Paths are single-quoted via `camera_cli_utils::shell_quote()`. The
`mscal-cli` binary is found via `find_mscal_cli_binary()` (same helper used
by the camera calibration panels).

## Output directory behavior

- `std::filesystem::create_directories()` is called before running.
- If creation fails, execution is aborted with a non-crashing error message.
- Allows the user to specify a directory that does not yet exist.

## Auto-load Allan artifacts behavior

On exit 0:

1. `generated_artifact_dir` ← `output_dir`
2. `generated_allan_curve_path` ← `output_dir/allan_curve.csv`
3. `generated_noise_summary_path` ← `output_dir/allan_noise_summary.csv` (if present)
4. If `auto_load_allan_artifacts` is checked, calls
   `trigger_imu_allan_load_from_dir(output_dir)` which sets the Allan curve
   preview state and loads via the existing M6i3 `trigger_load()` path.

The M6i3 Allan Curve Review section continues to support manual artifact
loading independently of this panel.

## Smoke / headless validation

```bash
./build/system-deps/apps/mscal_gui/mscal-gui \
  --imu-calibrate-input tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-calibrate-output-dir /tmp/mscal_m6i4_smoke \
  --imu-calibrate-sensor-id imu0 \
  --imu-calibrate-profile default \
  --smoke-exit-after-imu-calibrate
```

Expected stdout:
```
smoke-exit-after-imu-calibrate: ok (exit=0 allan_curve=found dir=/tmp/mscal_m6i4_smoke)
```

The smoke:
- Creates the output directory if missing.
- Runs imu-calibrate on the committed 8192-row fixture.
- Checks exit 0 and `allan_curve.csv` presence.
- Exits 0.

## Manual visual validation

No display available in this CI environment. Manual steps:

1. `./build/desktop-dev/apps/mscal_gui/mscal-gui`
2. Go to **IMU Calibration**.
3. Load `tests/fixtures/imu_allan/matlab_reference_input.csv` — confirm raw preview.
4. Fill **Output Dir**: `/tmp/mscal_m6i4_manual`.
5. Confirm command preview updates.
6. Click **Run IMU Calibration**.
7. Confirm no crash, exit code 0 displayed.
8. Confirm stdout shows imu-calibrate progress.
9. Confirm Allan Curve Review auto-loads: log-log plots and noise table update.

## Known limitations

- **Synchronous / blocking** — GUI freezes while imu-calibrate runs (~1-2 s
  on the committed fixture; longer on real data). Async progress deferred.
- **No cancel / progress bar** — deferred to a future wave.
- **No imu-allan-debug execution** — only `imu-calibrate` is wired.
- **No calibration_report.md generation** — deferred.
- **No IMU artifact schema normalization** — CSV/YAML inconsistency not
  addressed.
- **No live IMU stream** — not in scope.
- **No session persistence** — execution state is in-memory only.
- **stdout_text captures merged stdout+stderr** (popen 2>&1); `stderr_text`
  field in the state struct is available but not separately populated in this
  prototype.
