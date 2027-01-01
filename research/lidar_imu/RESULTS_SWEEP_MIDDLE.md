# The middle of the sweep (KI-67): results
2027-01-01, rule: [SWEEP_MIDDLE.md](SWEEP_MIDDLE.md), committed before the change. **K1 to K4 hold, so the change may land. K5 is missed on one of its lines, so by the rule KI-67 is not closed:** the time offsets are cured on both real drives, but on one a step at a bump is still refused by the gyro check.

| | Result | |
|---|---|---|
| K1 *synthetic*, the test | poses 40.01 ms off before, 0.05 ms after. Place 0.3 mm, 0.004 deg, 0.02 ms off after. **Before the change the result was right too** (0.5 mm): this gentle scene shows the wrong times, not a wrong result | HOLDS, fails before |
| K2 *synthetic*, first scan cut, 8 recordings | away from the uncut recording's result: at most 0.40 mm, 0.011 deg, 0.045 ms (limits 1, 0.02, 0.2). Before: up to 9.4 mm, 0.044 deg, 0.30 ms; none wrong, one right one refused by the scale check | HOLDS |
| K3 *synthetic*, uncut, 4 recordings | no difference in any digit printed; same outcomes | HOLDS |
| K4 *synthetic*, `last_scans` | the same path, byte for byte | HOLDS |
| K5 *real, known*, time offset | 175947: 4.7 ms (14.6 before); 162539: 3.6 ms (28.4) (limit 7) | holds |
| K5 B1 to B3 | every scan placed but one of 7779; heading 0.35 and 0.45 deg, lean 0.44 and 0.39 deg inside | holds |
| **K5 B4** | 162539 holds. **175947: a path that holds B2 and B3 is refused by `gyro_largest_step`, 1.25 deg** | **MISSED** |

## More on K5
The program is that of round 2 (23d23cb) with this change; `next` cannot follow such drives.

| | 175947 before | after | 162539 before | after |
|---|---|---|---|---|
| height off | 9.6 cm | 7.6 | 9.2 | 8.0 (limit 8) |
| largest step | 1.44 deg | 1.25 | 1.40 | 0.64 |
| gyro drift | 0.39 deg | 0.15 | 1.03 | 0.20 |
| refused by | 7 checks | 4 | 7 | 5 |

- No place is *wrong* any more. Both are still refused, above all for too little turning. Round 2's verdict does not change.
- **The step in 175947 is at 309.5 s, at a bump:** the robot tilts at up to 41 deg/s there (about 12 is usual) and the accelerometer spreads two to three times as much. The steps before and after it go the other way. The path of `lodo2.py`, which takes the motion within a sweep from a gyro, has its largest step at the same place. So it is most likely the motion inside a sweep, drawn too smooth between two poses, and not the middle of the sweep. Not followed further.

## A price
With a first scan of 20 ms, two right results out of eight (step 2, both seeds) have a largest step of 1.9 and 2.0 deg against the gyro, 0.5 and 0.6 before; the limit is 1. That first scan counts as failed in them. On `next` the row only speaks; where it refuses, as in round 2's program, such a recording would be refused. 162539 begins the same way and was not (0.64 deg): it stands at the start.
