# IMU noise (Allan variance) — evidence log

Algorithm `imu_noise.allan` 1.0.0: overlapping Allan deviation per axis, ported from legacy
`backends/allan_variance` (itself a port of `references/matlab/imu_allan/AllanVar.m`).

## Units (re-derived, 2026-10-22)

For an axis measured in rad/s (gyro) or m/s² (accel), with u = rad or m:

| coefficient | Allan model | SI unit | display conversion |
|---|---|---|---|
| N (white noise) | σ(τ) = N / √τ | u/s/√Hz = u/√s | gyro: × (180/π)·60 → deg/√h; accel: × 60 → m/s/√h |
| K (rate random walk) | σ(τ) = K·√(τ/3) | u/s²/√Hz = u/s^1.5 | gyro: × (180/π)·3600·60 → deg/h/√h; accel: × 60 → m/s²/√h |
| B (bias instability) | min σ = B·√(2 ln2/π) | u/s | gyro: × (180/π)·3600 → deg/h; accel: /g·10⁶ → µg |

Time factors: 1/√s = 60/√h, 1/s = 3600/h, 1/s^1.5 = 216000/h^1.5.

`ErrorModel.m` converts K with `rad2deg(K)/60`. That equals none of the units above (it would be
deg·√h/s², not a rate random walk unit); the dimensionally correct factor to deg/h/√h is
(180/π)·216000. The legacy C++ copied the MATLAB factor, so MATLAB parity could not catch it.
vNext keeps SI values as the primary result and derives display units from first principles;
`test_imu_noise` checks the factors and, independently of MATLAB, recovers K from a synthetic
bias random walk with known density (pinning K's definition). The MATLAB scripts in
`references/matlab` are unchanged.

## Synthetic and parity (automated)

- `Allan.MatchesMatlabGoldenFixture`: all 82 τ rows × 6 axes within 1e-9 relative of MATLAB;
  N, K, B, τ_B within 1e-6 (port fidelity).
- `Allan.RecoversWhiteNoiseDensity`: N within 5% (400 k samples).
- `Allan.RecoversRateRandomWalkDensity`: K within 25% (one 40 000 s realisation).
- `EveryOtherRowMissingIsNotAccepted`: every other sample lost fails `rate_jitter` (1.2.0; before, the halved rate read
  as regular and the densities came out √2 too high: `imu_loss.md`).
- `e2e_cli_imu`: the 82 s fixture runs, acceptance correctly FAILS on the duration check
  (< 7200 s), adoption is refused, a diagnostic export (incl. `imu.yaml`) is written.

## TUM-VI `dataset-calib-imu-static2` (reference comparison, 2026-10-22)

79 964 381 samples, 401 089 s (111.4 h) at 199.4 Hz, temperature 30.8–40.6 °C. Run time 42 s
(dev PC, 6 axes, 3 in parallel); peak RSS 7.9 GB including the memory-mapped 5.1 GB file.

| | TUM published (from their Allan plots) | mscal x / y / z | mscal mean |
|---|---|---|---|
| gyro N [rad/s/√Hz] | 8.0e-5 | 8.61e-5 / 7.30e-5 / 7.72e-5 | 7.88e-5 |
| accel N [m/s²/√Hz] | 1.4e-3 | 1.33e-3 / 1.02e-3 / 1.51e-3 | 1.29e-3 |
| gyro K [rad/s²/√Hz] | 2.2e-6 | 3.2e-7 / 3.17e-6 / 2.08e-6 | 1.86e-6 |
| accel K [m/s³/√Hz] | 8.6e-5 | 1.95e-4 / 1.13e-4 / 4.0e-5 | 1.16e-4 |
| gyro B [deg/h] | — | 12.1 / 6.2 / 6.1 | |

Acceptance validation: Passed (duration, rate jitter 0.6%, split-half white-noise consistency
0.5%). Advisory `static_gravity_deviation` fails: the mean accel magnitude is 10.57 m/s², i.e.
the raw accelerometer is not scale/bias calibrated — expected for raw IMU data, recorded as
evidence rather than a blocker.

Open: memory use for the 16 GB Jetson (process one axis at a time there if needed); Allan K
and B estimates from a single recording are noisy (factor-of-2 differences between axes).
