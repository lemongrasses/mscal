# IMU Allan-variance algorithm (M2a)

This document is the algorithmic contract for the
`mscal::backend::allan_variance` module introduced in Phase 1 M2a. It
exists to make the MATLAB-compatible mode auditable line-for-line
against the two reference files kept under
[`references/matlab/imu_allan/`](../references/matlab/imu_allan):

- `AllanVar.m`   — per-axis Allan-deviation + noise-fit routine.
- `ErrorModel.m` — calling harness that drives `AllanVar.m` for the
  three gyro and three accel axes and renders the noise-table report.

The first implementation wave delivers exactly the MATLAB-compatible
overlapping algorithm. Other Allan modes (classic non-overlapping,
total-variance, etc.) are reserved by the `AllanComputationMode` enum
but not implemented in M2a.

## Algorithm

For each axis the input is a length-`L` series `data[k]` sampled at a
uniform interval `t0` seconds. The MATLAB pipeline is:

1. **Integrated signal** (`AllanVar.m` line 2):
   ```text
   theta[k] = (sum_{i=0..k} data[i]) * t0
   ```

2. **Cluster-size schedule** (lines 4–8):
   ```text
   maxM = 2^floor(log2(L / 2))
   m    = logspace(log10(1), log10(maxM), maxNumM)   % length maxNumM
   m    = ceil(m)
   m    = unique(m)
   tau  = m * t0
   ```
   `logspace(a, b, n)` includes both endpoints, so the first cluster
   size is always 1 and the last is always `maxM`. `unique` preserves
   order; in C++ we rely on the schedule being non-decreasing and
   skip duplicates as we emit.

3. **Overlapping Allan deviation** (line 13–16):
   ```text
   for each cluster size m_i:
     N_i  = L - 2*m_i
     tau  = m_i * t0
     var  = sum_{k=0..N_i-1} (theta[k+2*m_i]
                              - 2*theta[k+m_i]
                              + theta[k])^2
            / (2 * tau^2 * N_i)
     adev = sqrt(var)
   ```
   This is the *overlapping* form: every starting offset `k` from `0`
   to `L - 2*m_i - 1` contributes a triple-difference into the sum.
   The divisor matches AllanVar.m exactly.

4. **Sampling-interval estimation** (`ErrorModel.m` line 23):
   ```text
   fs = 1 / mean(diff(Timestamp))
   t0 = 1 / fs
   ```
   The mscal implementation derives `t0` from the canonical
   `ImuDataset` timestamps the same way: mean dt across all gap
   pairs. **We do not silently resample.** When timestamps are
   non-monotonic, duplicated, or visibly irregular, `AllanOptions`
   controls whether to reject the dataset outright or warn:

   - `reject_duplicate_timestamps`        (default `true`)
   - `reject_non_monotonic_timestamps`    (default `true`)
   - `timestamp_jitter_warning_ratio`     (default `0.05`)
     emits a warning when `max|dt - mean_dt| / mean_dt` exceeds this
     ratio.

5. **Per-axis dispatch** (`ErrorModel.m` lines 36–73):
   The MATLAB harness runs `AllanVar` once per axis with axis-family
   thresholds (gyro vs. accel). The mscal implementation does the
   same, extracting `gyro_x/y/z` and `accel_x/y/z` from the canonical
   `ImuDataset::samples` vector.

## Noise-coefficient fits

`AllanVar.m` fits three coefficients per axis. The mscal
implementation in
[`backends/allan_variance/src/allan_noise_fit.cpp`](../backends/allan_variance/src/allan_noise_fit.cpp)
mirrors each step.

### Random Walk (N), slope `-1/2`

```text
selected = tau where tau < rw_tau_lim
dlogadev = diff(log10(selected_adev)) / diff(log10(selected_tau))
i        = argmin |dlogadev - (-0.5)|
b        = log10(adev_sel[i]) - (-0.5) * log10(tau_sel[i])
N        = 10^b
```

The MATLAB expression `slope*log(1) + b` evaluates to `b` because
`log(1) = 0` (and MATLAB's `log` is the natural log). We preserve
that exact derivation.

### Rate Random Walk (K), slope `+1/2`

```text
selected = tau where tau > rrw_tau_lim
dlogadev = diff(log10(selected_adev)) / diff(log10(selected_tau))
i        = argmin |dlogadev - 0.5|
b        = log10(adev_sel[i]) - 0.5 * log10(tau_sel[i])
K        = 10^(0.5*log10(3) + b)
```

### Bias Instability (B), slope `0`

```text
% MATLAB selection (preserved bug-for-bug in matlab_legacy mode):
selected = tau(b_tau_lim(2) > 1 & tau < b_tau_lim(2))
%                ^^^^^^^^^^^^^^^^^^^^
%   This scalar comparison degenerates to "always true" whenever
%   the upper limit is greater than 1 (true for every ErrorModel.m
%   default). The lower limit b_tau_lim(1) is NOT used by the
%   reference MATLAB code.

dlogadev   = diff(log10(adev_sel)) / diff(log10(tau_sel))
tol        = sqrt(1 / maxNumM)
candidates = positions where |dlogadev| < tol
c          = argmin_{c in candidates} log10(adev_sel[c])
b          = log10(adev_sel[c])             % slope = 0 → intercept = value
tauB       = tau_sel[c]
scfB       = sqrt(2 * log(2) / pi)
B          = 10^(b - log10(scfB))           % = adev_sel[c] / scfB
```

`AllanOptions::matlab_legacy_bias_upper_bound_only` is `true` by
default. Set it to `false` to apply both bounds (`tau >= tau_lower &&
tau < tau_upper`); this is more intuitive but no longer
MATLAB-identical.

## Default tau thresholds

The defaults in `AllanOptions` exactly match the constants written at
the top of `ErrorModel.m` (lines 28–33):

| Family | Coefficient | Threshold              | Default |
|--------|-------------|------------------------|---------|
| gyro   | N (ARW)     | `tau < rw_tau_lim`     | `1e2 s` |
| gyro   | K (ARRW)    | `tau > rrw_tau_lower`  | `1e1 s` |
| gyro   | B (GBI)     | `[tau_lower, tau_upper)` (upper only in legacy mode) | `[1e0, 1e3] s` |
| accel  | N (VRW)     | `tau < rw_tau_lim`     | `1e2 s` |
| accel  | K (ACRW)    | `tau > rrw_tau_lower`  | `1e1 s` |
| accel  | B (ABI)     | `[tau_lower, tau_upper)` (upper only in legacy mode) | `[1e0, 1e3] s` |

`max_num_m` defaults to `100` (the `sampling density` line of
`ErrorModel.m`).

## Unit conventions

All coefficients in `ImuAllanResult` are in canonical SI units:

| Coefficient | Gyro raw           | Accel raw          |
|-------------|--------------------|--------------------|
| N           | rad/s/sqrt(Hz)     | (m/s^2)/sqrt(Hz)   |
| K           | rad/s*sqrt(Hz)     | (m/s^2)*sqrt(Hz)   |
| B           | rad/s              | m/s^2              |
| tauB        | s                  | s                  |

The `imu-allan-debug` CLI (M2a) and the production `imu-calibrate` CLI
(M2b) emit converted coefficients alongside each raw value, matching
the `ErrorModel.m` table column conventions:

| Conversion         | Formula                              | Reported unit      |
|--------------------|--------------------------------------|--------------------|
| N → deg/sqrt(h)    | `rad2deg(N) * 60`                    | `deg/sqrt(h)`      |
| K → deg/s*sqrt(h)  | `rad2deg(K) / 60`                    | `deg/s*sqrt(h)`    |
| B → deg/h          | `rad2deg(B) * 3600`                  | `deg/h`            |
| GBT → h            | `tauB / 3600`                        | `h`                |
| N → (m/s)/sqrt(h)  | `N * 60`                             | `(m/s)/sqrt(h)`    |
| K → (m/s^2)/sqrt(h)| `K / 60`                             | `(m/s^2)/sqrt(h)`  |
| B → mGal           | `B * 100000`                         | `mGal`             |
| ABT → h            | `tauB / 3600`                        | `h`                |

The conversion factors come straight from
[`ErrorModel.m`](../references/matlab/imu_allan/ErrorModel.m) lines
47–50 and 78–81. We document them explicitly so no future caller has
to reverse-engineer them.

## Known limitations

The following are out of scope for M2a and are listed here so callers
do not depend on them by accident:

- **No resampling.** Datasets with strong jitter are warned about
  (or rejected, depending on `AllanOptions`) but never resampled.
- **Uniform sampling assumed.** `t0` is the mean dt; the rest of the
  pipeline treats it as constant.
- **No outlier removal.** The MATLAB script contains a commented-out
  `rmoutliers(vecnorm(...))` block (lines 18–21 of `ErrorModel.m`).
  We did not port it. If future calibration profiles want outlier
  removal it lands as an `AllanOptions` flag, not silently.
- **Bias fit may legitimately fail.** If no near-zero-slope window
  exists inside the selection, `AllanAxisNoise::bias_fit_index` is
  set to `kInvalidFitIndex`, `bias_instability == 0.0`, and a
  warning is appended to `ImuAllanResult::warnings`. The caller
  must check `bias_ok()` before consuming the value.
- **Local-slope match, not least-squares.** Both N and K are
  anchored at the *single* data point whose local log-slope is
  closest to the target slope, exactly as `AllanVar.m` does. We do
  not run a least-squares fit across a range of points. A LS variant
  may land in M2b behind a non-default option.
- **Quality gating lives in `imu-calibrate` (M2b).** The Allan backend
  itself never fails a calibration run; `calibration/imu_calibration`
  evaluates `default` / `relaxed` profiles and maps failures to CLI
  exit code `3`. Timestamp problems caught inside the Allan path
  (duplicate / non-monotonic samples) return exit code `2` before the
  quality gate runs.

### Production CLI (`imu-calibrate`)

`imu-calibrate` writes six artifacts under `--out` (see README). The
`allan_curve.csv` file is a verbatim dump of backend curves: when
`L - 2*m = 0` at the largest cluster size, ADEV is **NaN** and must remain
so. Quality metrics count `*_nan_adev_tail_count` separately from finite
points; NaN rows must not crash checks.

Coefficient fields in `result.yaml` always include `*_ok` booleans. When a
fit fails, raw values are zero and conversions are derived from those zeros
— **do not treat coefficients as valid unless the corresponding `*_ok` flag
is true.**

Exit codes: `0` success; `1` user/unsupported format; `2` dataset/Allan
input error; `3` quality gate failure (artifacts still written).

## MATLAB golden parity (M2a1)

End-to-end parity is locked by committed fixtures under
[`tests/fixtures/imu_allan/`](../tests/fixtures/imu_allan/):

| Artifact | Generator | Notes |
|----------|-----------|-------|
| `matlab_reference_input.csv` | `generate_matlab_reference_input.py` | 8192 × 100 Hz; analytic signals only |
| `matlab_reference_allan_curve.csv` | `generate_matlab_allan_golden.m` | Calls `AllanVar.m`; **not** C++ |

Regeneration commands (repository root):

```bash
python3 tests/fixtures/imu_allan/generate_matlab_reference_input.py
matlab -batch "run('tests/fixtures/imu_allan/generate_matlab_allan_golden.m')"
```

`e2e_imu_allan_matlab_parity` compares C++ `imu-allan-debug` output against the
golden CSV. Tolerances: ADEV relative ≤ 1e-3 / absolute ≤ 1e-12; N/K/B relative
≤ 5e-3 / absolute ≤ 1e-12. Rows where MATLAB yields `NaN` ADEV (e.g. when
`L - 2*m = 0` at the largest cluster size) must also be `NaN` in C++; the M2a1
backend change emits those rows instead of dropping them.

Observed max errors on the committed golden (well inside tolerance): ADEV rel
~5e-12, N/K/B rel ~7e-12.

## Cross-references

- EuRoC IMU adapter: [`euroc_dataset_adapter_design.md`](euroc_dataset_adapter_design.md) (`euroc_imu`, M5al); `imu-calibrate --imu-format euroc_imu`
- EuRoC dataset compatibility review: [`manual_validation/euroc_calibration_dataset_review.md`](manual_validation/euroc_calibration_dataset_review.md)
- Reference MATLAB: [`references/matlab/imu_allan/AllanVar.m`](../references/matlab/imu_allan/AllanVar.m), [`references/matlab/imu_allan/ErrorModel.m`](../references/matlab/imu_allan/ErrorModel.m)
- C++ public API: [`backends/allan_variance/include/mscal/backend/allan_variance/`](../backends/allan_variance/include/mscal/backend/allan_variance)
- Unit tests: [`tests/unit/test_allan_variance.cpp`](../tests/unit/test_allan_variance.cpp)
- E2E debug surface: [`tests/e2e/e2e_imu_allan_debug.py`](../tests/e2e/e2e_imu_allan_debug.py)
- E2E production CLI: [`tests/e2e/e2e_imu_calibrate.py`](../tests/e2e/e2e_imu_calibrate.py)
- Production orchestration: [`calibration/imu_calibration/`](../calibration/imu_calibration/)
- MATLAB parity harness: [`tests/e2e/e2e_imu_allan_matlab_parity.py`](../tests/e2e/e2e_imu_allan_matlab_parity.py)
- Parity fixture contract: [`tests/fixtures/imu_allan/README.md`](../tests/fixtures/imu_allan/README.md)
