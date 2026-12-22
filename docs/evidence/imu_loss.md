# Lost IMU samples — what they do to each calibration, and the rule that follows (2026-12-17)

Why: KI-11 made mscal count unusable IMU rows; the owner then asked for acceptance checks that look at the missing
share, consecutive gaps, sample timing and what each algorithm does with them, not at an arbitrary percentage.

Evidence type: **recorded data with loss injected by a script** (EuRoC `imu_april`, TUM-VI `calib-imu2` 1024 px, Hilti
2021 `uzh_run2` 10–60 s), scored against the published references with the tolerances registered for the benchmark
(`benchmark_plan.md`: camera–IMU 0.5°, 20 mm, 2 ms), and one synthetic noise recording. No hardware. The injected loss
is a model: no recording of this rig with real loss exists yet.

## What is measured

- **Missing samples**: an interval longer than the sensor's own one held samples that are not there. The sensor's interval
  is the median, unless most intervals are whole multiples of a shorter one (half of the samples lost at random), or no
  common interval exists (receive times that come in bursts: then the median of the rate over 1 s, or the rate between the
  gaps when most seconds hold one). Rows without a usable value count as missing.
- Against the known truth on more than 30 damaged copies at a steady rate, the estimate was within about 0.1 percentage
  points in nearly all; the worst read 58 % for 61 %.
- **Cannot be seen**: loss so regular that a steady slower rate is left, when no row is left behind ("every 2nd" below
  reads 0 % missing).
- **Bursts** (samples handed over several at a time) are late, not lost. Over a long interval, only what the second after
  it did not bring either counts as missing. 36 synthetic complete streams (100 to 400 Hz, 2 to 20 at a time) read 0 %.
  The price: in such a stream a loss shorter than 50 ms is not seen, and only the gaps over 50 ms are named.
- **Uneven times and a gap in every second** (added 2026-12-17: the rate over 1 s took such loss for the normal rate, and
  the rig's recording with 80 ms cut out of every 600 ms read 0.05 % instead of 14 %). Now 14 %. In 138 synthetic streams
  (100 to 400 Hz; steady, in pairs, jittered, in batches) up to 0.2 s cut out of every 0.6 s reads within 2 percentage
  points, with one exception (29 % for 33 %), and samples held back and then handed over at once read at most 0.5 %. Still wrong:
  half of every second lost in an uneven stream reads about 0 % (the gaps are named), and samples held back and then
  handed over only a little faster than normal read as loss (5 to 50 %); a queue that is emptied does not do that.
  Acceptance does not use these numbers: `imu_support` looks at the gaps themselves.
- **No false alarm** on the healthy recording of the rig (2026-12-16, receive times, 9139 samples): intervals of 0.1 to
  45.9 ms around a 10 ms mean, no loss reported. A rule of "3 times the mean interval" calls 23 of those intervals gaps.
- **A gap** is an interval over 50 ms (`data::kImuGapS`). A pair of frames or scans with a gap between them is left out
  of the solution; before, the motion was interpolated through it. `imu_support` is the share of pairs that remain.

## Late or lost: the device's own stamps (added 2026-12-22)

On receive times a held-up computer looks like a loss. A recording of mscal keeps the device's stamps beside them
(`device_stamps.csv`), and these now say what was lost, if the clock increases throughout, keeps the host's pace (0.5 s + 1 %) and
does not step. Recorded data: the rig's camera + IMU recording of 2026-12-16 with evenly renumbered stamps, replayed at real speed
beside the test suite. The last two rows are copies of the first with rows removed by a script.

| Recording | Rows removed | Reported before | Reported now |
|---|---|---|---|
| replay 1, 9139 of 9139 rows there | 0 | 234 | none |
| replay 2, 9139 of 9139 rows there | 0 | 215 | none |
| replay 1, one gap of 1.2 s | 120 | 351 | 120 |
| replay 1, one gap of 0.6 s and 37 single rows | 97 | 331 | 97 |

Synthetic tests: late, lost, both, a clock that stands still, steps, or gets its satellite time in the middle
(`ImuRows.TheDevicesOwnClockTellsLateFromLost`, `CollectTest.ALateSampleIsNotAMissingOne`,
`ImuCapture.LateSamplesDoNotBreakTheSegmentAtRest`). With a clock that stands still the old estimate, and its false alarm, remain.

## Camera–IMU: the share of samples decides nothing, the gaps do

`rep G/P`: a gap of G s every P s. `one G@S`: one gap of G s from S s. "Other checks": every Mandatory and Required check
except `imu_support`. Rotation and translation are distances from the published reference.

### EuRoC imu_april (71.9 s, 200 Hz)

| Loss | Share of pairs | Rotation | Translation | Shift | In tolerance | Other checks |
|---|---|---|---|---|---|---|
| none | 1.00 | 0.332° | 9.1 mm | −0.20 ms | yes | pass |
| random 50 % | 0.98 | 0.322° | 9.0 mm | −0.16 ms | yes | pass |
| every 2nd | 1.00 | 0.342° | 9.2 mm | −0.20 ms | yes | pass |
| one 1@30 | 0.99 | 0.334° | 9.9 mm | −0.18 ms | yes | pass |
| rep 0.1/2 | 0.93 | 0.356° | 8.4 mm | −0.27 ms | yes | pass |
| rep 0.2/2 | 0.88 | 0.394° | 9.2 mm | −0.37 ms | yes | pass |
| one 10@20 | 0.86 | 0.359° | 9.0 mm | −0.19 ms | yes | pass |
| rep 0.2/1.5 | 0.83 | 0.300° | 13.0 mm | −0.30 ms | yes | pass |
| rep 0.5/2 | 0.73 | 0.484° | 13.7 mm | −0.86 ms | yes | fail |
| rep 0.7/2 | 0.63 | 0.458° | 16.5 mm | −0.45 ms | yes | fail |
| one 30@15 | 0.57 | 0.291° | 11.3 mm | −0.11 ms | yes | pass |
| rep 0.9/2 | 0.53 | 0.371° | 11.9 mm | −0.17 ms | yes | pass |
| rep 2/4 | 0.51 | 0.187° | 9.4 mm | +0.60 ms | yes | fail |
| rep 0.95/2 | 0.51 | 0.330° | 9.8 mm | −0.02 ms | yes | fail |
| **rep 1.5/3** | **0.49** | 0.390° | **20.6 mm** | −0.58 ms | **no** | **pass** |
| rep 3/5 | 0.42 | 0.472° | 11.4 mm | +0.47 ms | yes | fail |
| one 45@10 | 0.36 | 0.606° | 39.8 mm | +1.84 ms | no | fail |
| rep 1.9/3 | 0.35 | 0.255° | 27.3 mm | −0.25 ms | no | fail |
| rep 3.5/5 | 0.31 | 0.553° | 14.3 mm | −0.30 ms | no | fail |
| rep 16/20 | 0.25 | 0.724° | 7.3 mm | +0.14 ms | no | fail |
| one 55@10 | 0.24 | 0.278° | 32.7 mm | +1.08 ms | no | fail |
| rep 8/10 | 0.23 | 0.481° | 6.9 mm | +0.64 ms | yes | fail |
| one 60@5 | 0.17 | 0.425° | 17.8 mm | +1.96 ms | yes | fail |

### TUM-VI calib-imu2, 1024 px

| Loss | Share of pairs | Rotation | Translation | Shift | In tolerance | Other checks |
|---|---|---|---|---|---|---|
| none | 1.00 | 0.061° | 2.6 mm | +0.24 ms | yes | pass |
| random 50 % | 0.98 | 0.068° | 2.4 mm | +0.21 ms | yes | pass |
| rep 0.1/2, 0.2/2, 0.2/1.5, one 10@20 | 0.93 – 0.81 | ≤ 0.070° | ≤ 5.1 mm | +0.21 to +0.23 ms | yes | pass |
| rep 0.5/2 | 0.73 | 0.066° | 5.1 mm | +0.21 ms | yes | pass |
| rep 0.9/2 | 0.53 | 0.061° | 3.3 mm | +0.26 ms | yes | pass |
| rep 0.95/2 | 0.50 | 0.062° | 1.7 mm | +0.27 ms | yes | fail |
| rep 1.5/3 | 0.49 | 0.067° | 5.0 mm | +0.17 ms | yes | pass |
| rep 3.5/5 | 0.31 | 0.061° | 3.1 mm | +0.27 ms | yes | pass |
| rep 8/10 | 0.23 | 0.064° | 7.3 mm | +0.29 ms | yes | pass |
| five harder cases | 0.35 – 0.15 | ≤ 0.095° | ≤ 11.4 mm | +0.20 to +0.37 ms | yes | fail |

Reading:
- Half of the samples lost at random moves the EuRoC result by 0.02° and 0.3 mm. A limit on the missing share would
  refuse it for nothing.
- The existing checks (excitation, the two halves, residuals) catch all bad results but one: EuRoC `rep 1.5/3` passed
  them at 20.6 mm, just outside the 20 mm tolerance.
- Hence `imu_support` **≥ 0.5, Required**, in `camera_imu_rotation`, `camera_imu` and `lidar_imu`. Every result in the two
  tables that passes it and the other checks was in tolerance, down to a share of 0.53. Gaps that come more often than in these tables
  break that: see the next section.

Limits of the threshold, stated plainly:
- It rests on **one** marginal case, and was chosen on the same data it is judged by.
- It refuses results that were accurate (TUM-VI at 0.49, 0.31 and 0.23). Half of the recording is a reasonable thing to
  ask for, not a measured border.
- A threshold of 0.8 was tried first and refused accurate results without catching anything more.

Runs need at least 50 pairs without a gap, as before; samples that are always more than 50 ms apart are an error, not a
result. A run made before this rule has no `imu_support` record: validating it again gives **Inconclusive**, with "run the
task again". Validations already stored do not change, and an adopted result stays valid; the status says to run the task
again to apply the new check.

## Less than half lost is not enough by itself (added 2026-12-17)

The owner's decision: "being below 50% should not automatically imply sufficient data quality. The remaining usable motion and timing
continuity still need to satisfy the calibration requirements." What was tried, on the same two kinds of recording with
the same tolerances; the reference values played no part in the runs:

| What is left | What happens | What refuses it |
|---|---|---|
| Gaps every 1.02 to 1.08 s: pairs stay at 0.9, no or almost no second is whole | the run fails and names the gaps | fewer than 20 windows for the lever arm |
| Good data in one half only, or in one stretch of 4 to 16 s; the rest with 0.1 s lost every 0.6 s (pairs 0.76 to 0.96) | every result out of tolerance was refused (3 of 18 runs) | `segment_translation_diff`: a half without an estimate counts as disagreeing; also `gravity_magnitude` |
| One unbroken stretch of 5 to 30 s and nothing else (72 runs, `imu_support` set aside) | every result out of tolerance was refused (21 runs) | the two halves in nearly all, `residual_rms` in one |
| **Short gaps spread evenly, about one a second** | **10 of 117 EuRoC results that passed every check were out of tolerance**; none of 105 from TUM-VI | nothing |

In the last row both halves are equally thin and can agree by chance. `imu_support` does not see it: a pair needs 50 ms
without a gap, the lever arm about 1 s. The ten: 20.3 to 28.6 mm (eight) and 0.51° and 0.53° (two); pairs 0.63 to 0.88; whole windows
0.04 to 0.41. Undamaged, the same recording is 9.1 mm from its reference.

`lever_arm_support` (new, **Advisory**, `camera_imu` 1.5 and `lidar_imu` 1.2 validators) shows the share of the lever arm's windows
that had no gap. What it would do as a deciding check, among the results that pass everything else:

| Limit | EuRoC: wrong results still accepted | EuRoC: good results refused | TUM-VI: good results refused |
|---|---|---|---|
| none (today) | 10 of 10 | 0 of 107 | 0 of 105 |
| 0.1 of the windows | 5 | 17 | 31 |
| 0.2 | 3 | 31 | 42 |
| 0.3 | 2 | 49 | 55 |
| **0.5**, the same half as for the pairs | **0** | 78 | 79 |
| 10 s of windows, whatever the share | 4 | 21 | 42 |
| 30 s of windows | 0 | 70 | 85 |

Reading:
- No limit separates them; only half of the windows or 30 s refuses all ten, at the price of most of the good ones. These are all
  recordings with a gap every 0.7 to 5 s: one without gaps reads 1.0 and is never refused by a share.
- All wrong results come from one recording, with gaps made by a script, and most lie just outside the tolerance. Whether the check should
  decide is the owner's question; until then it is shown and decides nothing.
- The estimate's own standard deviation does not separate them either, and may not decide (requirement 4.12.13).
- `camera_imu_rotation` has no lever arm. Two of the ten are its concern: 0.51° and 0.53° at pair shares of 0.63 and 0.65, limit 0.5°.

Runs: EuRoC `imu_april` 222, TUM-VI `calib-imu2` 132 (20 of the planned ones not run, for time) and 24 on `imu1`, `imu3`, `imu4`; patterns
`rep` as above with seven phases each, and gaps of 0.06 to 0.4 s at random moments, 0.6 to 1.8 s apart on average.

Also fixed: when one half had no time shift, its default of 0 was compared with the other half's, and for an offset under 5 ms that
read as agreement. Such a half now counts as disagreeing, in all three kinds. No run is known in which it decided the outcome.

## LiDAR–IMU

The undamaged Hilti recording already fails validation (KI-4), so it can only show how far the result moves, not whether
the rule accepts and refuses correctly:

| Loss | Share of pairs | Rotation moves | Shift moves | Lever arm moves |
|---|---|---|---|---|
| random 50 % | 0.97 | 0.049° | −1.51 ms | 2.6 mm |
| one 10@20 | 0.83 | 0.069° | +0.07 ms | 5.3 mm |
| rep 0.1/2 | 0.90 | 0.105° | −0.28 ms | 18.0 mm |
| rep 0.2/2 | 0.85 | 0.162° | −2.19 ms | 18.2 mm |

The lever arm is more sensitive to frequent short gaps than in the camera–IMU recordings: each gap breaks a chain of
three scans, and 60 % of the triples are gone at `rep 0.1/2`. The threshold for `lidar_imu` is **carried over** from
camera–IMU, not derived. Its results stay candidates.

## IMU noise: here the share does matter

White-noise density is the spread of the samples times the square root of the interval. With a share *m* missing the
interval reads longer, and every white-noise density by 1/√(1−m): +41 % for half.

Synthetic, 8000 s at 200 Hz with every other row `nan`: the earlier version **passed** validation with densities about
√2 too high (all intervals were equal, at half the rate). Now `rate_jitter` compares the longest interval with the
sensor's own one, reads 1.0 against the limit of 0.2, fails, and says by how much the densities are off. The limit did
not change.

## Nothing changes without loss

Same inputs, program before (`3dd007d`) and after: every result value and every earlier check of EuRoC `camera_imu`,
`camera_imu_rotation`, `camera_imu` with Ceres refinement, Hilti LiDAR–IMU and the TUM-VI static noise recording
(79 964 381 samples) is identical. Only the new
diagnostic fields and, for the motion-based kinds, a passing `imu_support` check are added.

## Where it is shown

- `mscal dataset timing`: missing samples, their share and the gaps, in words and in `--json`.
- Messages of the runs: "caution: …" with the same sentence.
- IMU review window: seconds with missing samples in amber, and not counted into the segment at rest.
- LiDAR–IMU review window: pairs lost to gaps in the hint; "enough" asks for the same share as the check.
- Camera–IMU review window: **not yet**. The window and its rule are being reworked on `vnext/simple-collect`
  and take this over when the two branches are integrated.

Tests (synthetic): `GapsThatLeaveMostPairsAreStillJudgedByWhatIsLeft`, `AHalfWithoutATimeShiftDoesNotAgree`,
`LeverArmSupportIsShownAndDecidesNothing`, `TheLeverArmNamesTheGapsThatTookItsData`, `ImuRows.MissingSamplesAreEstimated`, `ImuRows.NpyRowsThatAreNotFiniteAreLeftOut`,
`MotionAcrossAnImuGapIsLeftOut`, `ImuGapsAreLeftOutAndCounted`, `EveryOtherRowMissingIsNotAccepted`,
`MissingSamplesBreakTheSegmentAtRest`, `SamplesInBurstsAreNotCalledMissing`, and the hint in `test_gui_flow`.
