# Stage B: results (synthetic, NID alone)

Run 2026-12-23 18:53 to 2026-12-24 00:34 with the files of commit a1a2943. Part 5 ran on 2026-12-24, 00:38 to 01:38, with a stop between. Lists and limits were written before the runs: README.md, WRONG_INPUTS.md and BAD_STARTS.md. Right = within 0.5° and 10 cm of the known answer. Four recordings per scene.

## 1. Start values: how many of 20 are right

| Scene | 1° | 2° | 5° | 10° | 5 cm | 10 cm | 20 cm | 50 cm | Reach (19 of 20) |
|---|---|---|---|---|---|---|---|---|---|
| 32 lines | 20 | 20 | 20 | 9 | 20 | 20 | 20 | 19 | 5°, 50 cm |
| 64 lines | 20 | 20 | 20 | 12 | 20 | 20 | 20 | 18 | 5°, 20 cm |
| 128 lines | 20 | 20 | 20 | 12 | 20 | 20 | 20 | 20 | 5°, 50 cm |
| 32 lines, moved up and down | 20 | 20 | 20 | 12 | 20 | 20 | 20 | 20 | 5°, 50 cm |
| 64 lines, 90 deg | 20 | 20 | 20 | 11 | 20 | 20 | 20 | 18 | 5°, 20 cm |
| 64 lines, easy (0.7 alike) | 20 | 20 | 20 | 15 | 20 | 20 | 20 | 20 | 5°, 50 cm |
| 64 lines, little alike (0.3) | 20 | 20 | 19 | 10 | 20 | 20 | 20 | 19 | 5°, 50 cm |

- Right fits are nearly all the same answer: medians 0.007 to 0.028° and 0.2 to 0.6 cm up to 5° and at every shift.
- 66 of these 1120 fits ended wrong: 59 from 10°, 6 from 50 cm, 1 from 5° (4.2° / 57 cm). What the checks say to them is in part 5.
- Turn and shift were tried one at a time here; both together (2° and 10 cm) in part 2.

Scenes that must be refused (2° / 10 cm, right of 20): one_plane 20 / 20, one_depth 12 / 12, far 18 / 20, no_texture 0 / 0.

## 2. Checks, 44 runs from 2° and 10 cm off

| Scene | Right | Refused | Largest error | By |
|---|---|---|---|---|
| The seven scenes above | 28 of 28 | 0 of 28 | 0.04° / 1.0 cm | largest difference of the halves 0.07° / 2.2 cm |
| one_plane | 4 of 4 | **4 of 4** | 0.14° / 1.6 cm | "not known" only |
| one_depth | 2 of 4 | **4 of 4** | 0.64° / 7.2 cm | "not known" 4, halves 3, other starts 1 |
| far | 2 of 4 | **4 of 4** | 0.15° / 263 cm | "not known" 4, halves 2, other starts 2 |
| no_texture | 0 of 4 | **4 of 4** | 2.5° / 18.7 cm | halves, other starts and near/far, 4 each |

- one_plane was found right although README.md said that turn and shift cannot be told apart there. Probably the wide view is enough on a wall without disturbances (not examined). It is still refused, as it must be.

## 3. Wrong inputs, 120 runs ("64 lines" and "32 lines")

| Input | Error | Wrong | Refused | Wrong and passed |
|---|---|---|---|---|
| Centre x ±10 px | 0.68 to 0.80° | 16 of 16 | 0 | **16** |
| Centre y ±10 px | 0.83 to 0.94° | 16 of 16 | 0 | **16** |
| Focal length ±1 % | up to 0.18° / 7.0 cm | 0 of 16 | 0 | 0 |
| Time ±10 ms, all turns to the left | about 0.2° | 0 of 16 | 0 | 0 |
| Time ±30 ms, all turns to the left | about 0.6° | 16 of 16 | 0 | **16** |
| Time ±10 ms, left and right | 0.13 to 0.19° | 0 of 16 | 16 | 0 |
| Time ±30 ms, left and right | 0.53 to 0.65° | 16 of 16 | 16 | 0 |
| None (control) | up to 0.02° / 0.8 cm | 0 of 8 | 0 | 0 |

Left against right turns saw all 32 of the left-and-right runs with a time offset, the halves 16 of them.

## 4. The 72 wrong results put in ("64 lines", 4 recordings)

0 of 288 pass, 0 of the 144 pairs. The own answer was accepted in all four; none of the 72 was taken out. Halves, other starts and near/far each refused all 288. **This says little:** on this scene each check simply finds the truth again.

## 5. Wrong results from bad start values, 66 fits

| | |
|---|---|
| Pass every check | **0 of 66** (5°: 0 of 1; 10°: 0 of 59; 50 cm: 0 of 6) |
| Refused by other starts / halves / near and far | 64 / 63 / 56 |
| Refused by one check only | 1 (other starts) |
| Small changes, share that makes it worse (not a check) | 0.05 to just under 1 |

The halves began at the same bad start as the run. Again on the easy scene, where a start 2° away often leads back to the truth; whether it holds on real data is for stage C.
