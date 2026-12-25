# KI-52: results of the counted run

Synthetic only. Rule: [QUICK_TURNS.md](QUICK_TURNS.md), closed before the first row. Run on 2026-12-25 from 06:47 to 08:05. All 69 rows are there, all from one program (step 1.3.1, checks 1.2.0, commit 1be17bb).

**Yes, wrong results pass.** After the quick turning of step 2 all 30 results are wrong, by 4 to 12 cm, and 8 of them pass every check. After the turning of step 3 none of 30 passes, although 29 are right.

**KI-52 stands.** My explanation for it was only half right: straightening the sweep is one cause, the matching of the scans is another.

## Part 1

| | Passes **and** wrong | Wrong | Right but refused | Place off, middle (largest) | Largest that passed | Path turns too much, right and down |
|---|---|---|---|---|---|---|
| Step 2, 32 lines | **3 of 10: shown** | 10 | 0 | 63 (101) mm | 66 mm | 4.0 and 4.3 % |
| Step 2, 64 lines | **2 of 10: shown** | 10 | 0 | 61 (123) mm | 60 mm | 4.1 and 4.3 % |
| Step 2, 128 lines | **3 of 10: shown** | 10 | 0 | 64 (119) mm | 70 mm | 4.1 and 4.3 % |
| Step 3, 32 lines | 0 of 10 | 0 | 10 | 12 (28) mm | none passed | 0.5 and 0.6 % |
| Step 3, 64 lines | 0 of 10 | 1 | 9 | 13 (31) mm | none passed | 0.5 and 0.6 % |
| Step 3, 128 lines | 0 of 10 | 0 | 10 | 14 (27) mm | none passed | 0.5 and 0.6 % |

- **Step 2:** more lines do not help. The rotation is right within 0.34° and the time within 2.1 ms in every row; it is always the place that is wrong. The 22 wrong results that were refused were refused by gravity, some by the scale or by the two halves as well. The passes come from three of the ten seeds.
- **Step 3:** by the rule, *"the checks refuse this way of turning, right or wrong"* (swings of 44° in 1.5 s about a point that strays by 5 cm). The scale check refuses all 30 (scale 0.68 to 0.93, limit 0.97). Whoever turns a rig about a point that hardly moves learns nothing about the scale. How much a person strays is my guess.
- **Which check should have caught it:** none looks at it. The LiDAR's path turned 3.6 to 5.6 % more than the gyro said, about the two axes of the circling, in every wrong step 2 result. In step 3 it was 0.2 to 0.8 %. Nothing compares the two today.

## Part 2: the explanation

"Too wide" is the mean of the excess to the right and down, as the rule has it.

| Step 2, 64 lines, seed | 201 | 202 | 203 | Written before | |
|---|---|---|---|---|---|
| as counted | +11.6 %, 123 mm | +13.5 %, 51 mm | +9.1 %, 52 mm | | |
| five passes | +7.9 %, 131 mm | +11.4 %, 64 mm | +4.7 %, 27 mm | more than 3 cm off in all three | **missed** in 203 |
| 20 sweeps a second | +1.8 %, 193 mm | +3.4 %, 30 mm | +1.1 %, 5 mm | too wide by a third or less | as written |
| scans that take no time | +0.3 %, 125 mm | +0.7 %, 47 mm | +2.0 %, 9 mm | too wide by a fifth or less, and less than 1.5 cm off | **missed** in all three |

- **The explanation does not hold as it was written.** Where nothing has to be straightened the path is hardly too wide any more, so that part is right. But two of three results are still wrong, by 5 and 12 cm.
- The rest comes from matching the scans: gravity is off in these rows, so the path tilts slowly while the rig turns. What the matching does wrong was found afterwards on development recordings, and its cure has a rule and seeds of its own.
- The rows with five passes ran with KI-55 (rotations that are no longer quite rotations after many passes), so they say little.

## What I had expected

- That nearly all of step 2 would be wrong by 5 to 12 cm: all were, by 4 to 12 cm.
- That about half of these would pass: 8 of 30.
- For step 3 1.5 to 5 cm, some wrong, nearly all refused: 0.6 to 3 cm, one wrong, all refused.

## Notes

- The run was stopped once at 07:05, at 27 rows, because the disk was filling up. The five rows under way were made again from the same seeds. It was paused from 07:12 to 07:16. No row was left out.
- The simulated points lie on the simulated walls within the range noise (rms 16 mm or less, noise 20 mm).
