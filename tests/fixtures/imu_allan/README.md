# tests/fixtures/imu_allan

MATLAB Allan-variance parity fixtures for the M2a Allan module.

## Expected files

To enable the `e2e_imu_allan_matlab_parity` test, drop the following
two files here. Both must be produced from the same IMU dataset run
through the reference MATLAB pipeline (`references/matlab/imu_allan/
ErrorModel.m`) with `maxNumM = 100` and the default tau thresholds.

1. `matlab_reference_input.csv` — IMU samples in the mscal canonical
   CSV layout (the same M1 columns: `t,wx,wy,wz,ax,ay,az`), in SI
   units (rad/s for gyro, m/s^2 for accel).

2. `matlab_reference_allan_curve.csv` — golden output produced by the
   MATLAB pipeline against the same input. Required columns:

   ```text
   tau_s,
   cluster_size_m,
   gyro_x_adev, gyro_y_adev, gyro_z_adev,
   accel_x_adev, accel_y_adev, accel_z_adev,
   gyro_x_N, gyro_y_N, gyro_z_N,
   gyro_x_K, gyro_y_K, gyro_z_K,
   gyro_x_B, gyro_y_B, gyro_z_B,
   accel_x_N, accel_y_N, accel_z_N,
   accel_x_K, accel_y_K, accel_z_K,
   accel_x_B, accel_y_B, accel_z_B
   ```

   The per-axis noise columns (`*_N`, `*_K`, `*_B`) are scalars that
   apply to every row of the file; either repeat the value on every
   row, or leave the cell empty after the first row — the parity
   harness reads the first non-empty value per column.

## Skip behavior

If either file is missing, the parity test prints

```text
MATLAB Allan golden output not found; parity test skipped.
```

and exits 0. The test is therefore safe to run in CI before the
golden file has been generated. Do NOT invent fake golden values.

## Generating the golden file

```matlab
cd references/matlab/imu_allan
ErrorModel    % select your IMU CSV via the uigetfile dialog
% After ErrorModel finishes, tau, adev, N, K, B per axis are in the
% workspace. Run a small helper script to write the CSV:
%   matlab_reference_allan_curve.csv
% See docs/imu_allan_algorithm.md for the column contract.
```
