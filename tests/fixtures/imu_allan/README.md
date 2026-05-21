# tests/fixtures/imu_allan

MATLAB Allan-variance golden parity fixtures for the M2a Allan module.

## Committed files

| File | Role |
|------|------|
| `matlab_reference_input.csv` | Deterministic IMU input (8192 samples @ 100 Hz) |
| `matlab_reference_allan_curve.csv` | Golden Allan curves + N/K/B/tauB from MATLAB |
| `generate_matlab_reference_input.py` | Regenerates the input CSV (analytic, no RNG) |
| `generate_matlab_allan_golden.m` | Runs `AllanVar.m` and writes the golden CSV |

Golden output is **not** generated from the C++ implementation.

## Input fixture

- **Samples:** 8192
- **Sample interval:** `dt = 0.01` s (100 Hz)
- **Duration:** ~81.91 s
- **Columns:** `t,wx,wy,wz,ax,ay,az` (SI units: rad/s, m/s²)
- **Signal model:** multi-tone analytic gyro + accel with slow drift; `az` includes
  nominal gravity `9.80665` m/s². No pseudo-random draws (cross-language safe).

Regenerate input:

```bash
python3 tests/fixtures/imu_allan/generate_matlab_reference_input.py
```

## Golden curve fixture

Produced by `generate_matlab_allan_golden.m`, which:

1. Adds `references/matlab/imu_allan/` to the MATLAB path.
2. Reads `matlab_reference_input.csv`.
3. Uses `ErrorModel.m` conventions (`fs = 1/mean(diff(Timestamp))`, `maxNumM = 100`,
   default tau thresholds).
4. Calls the user-provided `AllanVar.m` per axis.
5. Writes one row per cluster size in the shared tau grid (82 rows for this fixture).

Columns:

```text
tau_s, cluster_size_m,
gyro_x_adev, gyro_y_adev, gyro_z_adev,
accel_x_adev, accel_y_adev, accel_z_adev,
gyro_x_N, gyro_y_N, gyro_z_N,
gyro_x_K, gyro_y_K, gyro_z_K,
gyro_x_B, gyro_y_B, gyro_z_B,
gyro_x_tauB, gyro_y_tauB, gyro_z_tauB,
accel_x_N, accel_y_N, accel_z_N,
accel_x_K, accel_y_K, accel_z_K,
accel_x_B, accel_y_B, accel_z_B,
accel_x_tauB, accel_y_tauB, accel_z_tauB
```

Per-axis noise scalars (`*_N`, `*_K`, `*_B`, `*_tauB`) are repeated on every row.
The parity harness reads the first non-empty value per column.

The last row (`cluster_size_m = 4096`) has `NaN` ADEV values in MATLAB when
`L - 2*m = 0`; the C++ backend matches that behavior (M2a1 fix).

## Regenerating golden output

From the repository root, with MATLAB available:

```bash
python3 tests/fixtures/imu_allan/generate_matlab_reference_input.py
matlab -batch "run('tests/fixtures/imu_allan/generate_matlab_allan_golden.m')"
```

GNU Octave is **not** wired in CI for this wave; use MATLAB when regenerating.

## Parity test

`e2e_imu_allan_matlab_parity` (CTest) runs `mscal-cli imu-allan-debug` on the
input fixture and compares:

- Per-row `cluster_size_m` (exact integer match)
- Per-row ADEV (relative ≤ 1e-3, absolute ≤ 1e-12; matching NaNs allowed)
- Per-axis N / K / B from `allan_noise_summary.yaml` vs golden columns
  (relative ≤ 5e-3, absolute ≤ 1e-12)

If either fixture file is missing, the test prints
`MATLAB Allan golden output not found; parity test skipped.` and exits 0.

With both files committed (M2a1), CI runs the parity test and **must pass**.

## Observed parity (M2a1, headless-ci)

Typical max errors against this golden (MATLAB R20xx batch run):

- ADEV relative: ~5e-12
- ADEV absolute: ~3e-15
- N/K/B relative: ~7e-12
- N/K/B absolute: ~2e-13
