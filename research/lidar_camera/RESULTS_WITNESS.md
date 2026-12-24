# The pictures' turn as a check, and a new test for hidden points: results

Run 2026-12-24, synthetic only unless a line says otherwise. Degrees / centimetres. Rules, closed and hashed before each first counted run: TURN_CHECK.md, TURN_CHECK2.md, HIDDEN.md.

## Verdicts

| | Result |
|---|---|
| The pictures' turn as a check, version 1 | **Missed:** "the pictures' turn is no use as a check at this size of error" |
| The same, version 2 | **Passes for the OS1 with 32, 64 and 128 lines, in the synthetic scene.** Not shown on real data |
| New test for hidden points (KI-45), step 1 | **Missed, narrowly.** Step 2 and the second FARO run did not take place, KI-45 stays open |

Nothing goes into the product. Stage C's verdict stays, the held-out drives stay closed, KITTI was not run.

## The pictures' turn, version 1

For every pair of places the camera's turn from the picture matches alone is compared with the LiDAR's turn. Limit from seeds 21 to 30: 0.5186 deg. Judged on seeds 31 to 40, alarms of 10, the same for OS1-32, 64 and 128:

| Added motion error | none | 0.02 / 0.5 | 0.05 / 1 | 0.1 / 4 |
|---|---|---|---|---|
| Alarms | 0 | 0 (reported only) | **0** (8 needed) | **0** (8 needed) |

**Cause:** the camera's own turn. Seeds 31 to 40, 450 pairs: off by 0.053 deg in the median, by more than 0.39 deg in a quarter of the pairs; 48 % are under 0.05 deg. In three of the ten limit seeds the runs without error disagreed by 0.28 to 0.74 deg, which pushed the limit up. The LiDAR's turn without added error is off by 0.003 to 0.011 deg (median).

*After the result, proves nothing:* bad pairs mostly show themselves by a large calculated deviation. With only the pairs under 0.025 deg the runs without error and with 0.05 / 1 hardly overlapped on seeds 21 to 40. That led to version 2.

**Koide's four places** (real recording, information): two pairs only, so "not known". Camera against LiDAR 11.17 / 11.06 deg and 12.81 / 12.77 deg; with one mounting turn for both, 0.11 and 0.04 deg are left. The calculated deviations are 0.005 and 0.003 deg, so the pairs differ by far more than those say: **on real pictures the calculated deviation may flatter.** The LiDAR's part in the difference is not known.

## The pictures' turn, version 2

Only pairs whose camera turn has a calculated deviation under 0.025 deg, a number chosen after looking at seeds 21 to 40. Limit from seeds 41 to 50: **0.0328 deg** (the sum of `limit2.txt`, taken before seed 51 ran: c0ab24d0840f2710904ae8e6933c879c18f63464661ccd31a6188081ab2e4e5a). Judged on seeds 51 to 60:

| Of 10 recordings | No error: no alarm (9 needed) | 0.02 / 0.5: alarm (reported only) | 0.05 / 1: alarm (8 needed) | 0.1 / 4: alarm (8 needed) | Not known, counted as wrong |
|---|---|---|---|---|---|
| OS1-32 | 9 | 2 | 9 | 9 | 1 |
| OS1-64 | 9 | 1 | 9 | 9 | 1 |
| OS1-128 | 9 | 0 | 9 | 9 | 1 |

| Median disagreement [deg], lowest to highest | No error | 0.05 / 1 | 0.1 / 4 |
|---|---|---|---|
| OS1-32 | 0.019 to 0.027 | 0.038 to 0.056 | 0.075 to 0.101 |
| OS1-64 | 0.016 to 0.023 | 0.038 to 0.056 | 0.084 to 0.104 |
| OS1-128 | 0.017 to 0.023 | 0.038 to 0.055 | 0.078 to 0.101 |

- **No room is left without error:** 9 are needed and 9 were reached, because one recording is "not known".
- **Pairs left per recording, of 45:** 18, 30, 12, 31, 26, 10, 21, 16, 35 and 4 (seeds 51 to 60); 23, 27, 10, 14, 9, 19, 13, 21, 30 and 15 (seeds 41 to 50). Under 10 is "not known": one recording in each ten.
- The camera's turn of the pairs used is off by 0.019 deg in the median, 0.049 at 90 %, 0.11 at most (203 pairs).
- **0.02 deg / 0.5 cm is out of its reach.** In RINGS.md that error already made the halves refuse 8 of 10. So no alarm does not mean that the motion is good enough.
- On Koide's two pairs the calculated deviations are small (0.005 and 0.003 deg), and what is left is 0.11 and 0.04 deg, over this limit. Two pairs are "not known", so this is no alarm. It shows that the limit from the synthetic scene need not fit real pictures.

**What neither version can see:** the shift between places. A LiDAR error of 0.5 cm with a right turn passes.

## The new test for hidden points, step 1

Neighbouring returns are joined to surfaces, and a surface in front hides what lies behind it. 100 runs, seeds 21 to 30, against the truth of the scene.

| | Visible ground dropped, 0-40 m, worst band (limit 5 %) | Visible wall, worst band (5 %) | Visible edges (20 %) | Hidden points passed (10 %) | Of the points that pass, truly hidden | Ground kept, hidden ones counted too |
|---|---|---|---|---|---|---|
| 600 px, OS1-32 | 31.0 → 2.4 | 69.3 → 1.3 | 17.6 → 9.4 | 8.1 → 8.2 | 0.4 → 0.3 | 86.2 → 91.4 |
| 600 px, OS1-64 | 98.3 → 2.4 | 71.9 → 1.3 | 39.5 → 11.5 | 0.0 → 0.9 | 0.0 → 0.0 | 29.6 → 92.0 |
| 600 px, OS1-128 | 100.0 → 2.4 | 73.3 → 1.2 | 37.2 → 8.7 | 0.0 → 0.5 | 0.0 → 0.0 | 24.0 → 92.4 |
| 600 px, OS0-64 | 24.9 → 2.4 | 69.2 → 1.3 | 17.7 → 9.0 | 8.1 → 8.4 | 0.3 → 0.3 | 88.9 → 93.1 |
| 600 px, OS0-128 | 98.3 → 2.4 | 72.0 → 1.4 | 39.2 → 11.1 | 0.0 → 1.2 | 0.0 → 0.0 | 46.1 → 93.6 |
| 2400 px, OS1-32 | 0.2 → 1.8 | 0.1 → 1.5 | 0.6 → 10.0 | 84.7 → **11.3** | 3.3 → 0.5 | 98.7 → **89.1** |
| 2400 px, OS1-64 | 0.5 → 1.9 | 0.4 → 1.6 | 2.6 → 11.5 | 43.5 → 0.2 | 1.8 → 0.0 | 96.2 → **91.7** |
| 2400 px, OS1-128 | 15.9 → 2.1 | 0.7 → 1.2 | 6.5 → 8.8 | 3.8 → 0.2 | 0.2 → 0.0 | 88.1 → 92.5 |
| 2400 px, OS0-64 | 0.2 → 1.9 | 0.1 → 1.4 | 0.6 → 10.0 | 84.2 → **10.9** | 3.3 → 0.5 | 98.8 → 89.2 |
| 2400 px, OS0-128 | 0.5 → 1.8 | 0.4 → 1.6 | 2.5 → 11.4 | 42.8 → 0.2 | 1.7 → 0.0 | 96.1 → 91.8 |

Old → new, in per cent. Bold: outside its limit. "Ground kept" is judged only for an OS1 at 2400 px.

- **Why the sparse LiDARs let hidden points through:** their rings are 1.4 deg apart. At that spacing the fixed 2 deg rule still joins a jump of several metres, so no edge is seen there. This was seen on seed 11 before closing and written into the rule file; the 2 deg were not changed.
- *A remark:* **"Ground kept" also counts ground that is truly hidden,** so part of the fall is right. Of the visible ground the new test drops 1.2 to 1.9 % per band with OS1-32 and 64, the old one 0 to 0.5 %.
- **At the focal length where the fault was found (600 px) every LiDAR passes.** Whether the new test would change a calibration result is not known: no fit was made with it.
- `hidden_fits.py` (step 2) is here as it was hashed; it was never run.

## What to check first on the owner's standing recording (OS1 on the rig), in this order

To record: 10 places really apart (up to about 0.8 m to the side), turned about more than one axis, 10 s still at each; at the end roughly back to place 1 for another 10 s. Ground and things nearer than 10 m in the camera's view.

1. **Is it all there?** Model and number of lines, ring numbers, both clocks, pictures and scans at every place, the lens values that are in use. Nothing is fitted before this.
2. **Does the rig stand still?** Per place, first 5 s against last 5 s, scan and picture. This gives the noise, the best case for everything after it.
3. **Do the scans register?** All pairs. Say which pair is left out and how many remain. Loops of three places and the way back to place 1 should end at zero; what is left is a lower bound of the motion error, because an error that belongs to one place cancels in a loop.
4. **Do the pictures agree with the LiDAR's turn?** The turn check, version 2, limit 0.0328 deg from the synthetic scene. How many pairs are left; under 10 is "not known". It sees the turn only, and its limit is not proven on real pictures. So this first recording shows how large the number is there; an alarm is a reason to look, not yet a verdict.
5. **How many usable points are there,** nearer and farther than 10 m, and on how many rings, before any fit. The synthetic scene had 140 to 900 near ones; the check needs 200.
6. **Only then the calibration:** version 2 of the picture points, with its four checks as they are. A first rule file is closed before it, and says what 0.02 deg / 0.5 cm and 0.05 / 1 in step 3 would mean for trusting the answer.
7. **Against something from outside:** the board method on the same rig (`lidar_camera.target_planes`), and the rig's drawing for the shift. Without this no accuracy is claimed.

## sha256, as closed

- `TURN_CHECK.md` c1eb691b0a2c6177db8783843362984bd77235131a0e8625c51e9f1f7a6a11c8
- `turn_check.py` f1f7b900717dd59ac07dde824d1ebe87e172a493627ab721fcbdf3c46dc947bd
- `turn_judge.py` b5ba2401f2f8cbdf40178b1b1163ae905c578d5effe5c17262b8b844df25a1d4
- `TURN_CHECK2.md` 1204b0e504ad9f8e0f5d6b5dfb7be49eed2172d73cdeddd08533a6e20332ab7b
- `turn_check2.py` 91136e3966dca3c141ec2b8d8c4e1e1cacbe8f85f1c5fe125ce140b09f57027d
- `HIDDEN.md` c44a82d163ce1be359d03060f1b0406457a372c9fd160556a573a14f2da2cbb6
- `hidden_rings.py` 2bfc8ec778c9797f08dbd2f20d2d825271cf4655c5f768912abb73f6fdf85ad3
- `hidden_truth.py` 393d5f6eaf864a654d4ece9e3c9bda18f0f5255b765c8ee56fd56d5a196e4e6c
- `hidden_table.py` 33f2f8b2df8af7ffb642951e5035d052cab77973092795b3a32b29c0af9be44a
- `hidden_fits.py` 6448d103afde88a927a096c6b343d165ee5d3a52ae3d7aa6f3b185300270ddef
