# The thermal camera's lens: from recordings without a board, and what a proper recording needs

2026-12-31. Plan and rule, written before the runs: `thermal_intrinsics_plan.md`. Scripts: `research/thermal/`. Recordings of 2026-12-24,
160548 and 161504, 160 x 120 pixels. No data sheet was looked at; the camera model is not known.

## Bottom line

- **Focal length 165 +- 5 pixels** (3 %), horizontal field of view about 55 degrees. Two ways agree within 1 %. The rule is met.
- **Barrel distortion, k1 about -0.26: from one way only, not confirmed.** Not from this data: the middle of the picture, tangential terms.
- Good for a first projection or as a start value. **Not a calibration:** nothing here passed mscal's acceptance, nothing is to be adopted.
- A real one needs a recording with a checkerboard of a few large squares and sharp heat edges (below).

## Without a board (measured on the real recordings)

| Way | 160548 | 161504 | Mean and its error |
|---|---|---|---|
| A. Turning: points above the horizon against the gyro | 165.0 | 165.5 | 165.3 +- 2.7 |
| B. Paving: where the lines meet, against the heading | 165.5 | 163.7 | 164.6 +- 5.1 |
| C. Two line families at a right angle | not run | not run | open |

- **Error, by the plan:** scatter over blocks (A 0.3, B 1.0 and 0.7), half the difference of the recordings, lens share. The lens share decides:
  A 2.6 (camera up to 0.5 m ahead of or behind the IMU); B 4.5 (k1 between -0.5 and 0, which B does not solve) and up to 2 (middle +-8 px).
- **Rule:** A and B differ by 0.7 px (0.4 %; limits 5 % and two joint errors, 11.5 px), each error is under 5 %. The largest of the three, 5.1, is the error given.
- **No trend that matters** in A: 164.3 to 168.2 over contrast, turn rate, picture row and column, speed, left and right.
- **Time offset,** found by each way alone: -166 and -192 ms (A), -163 to -166 and -193 ms (B).
- **What the ways share:** the gyro's scale, the form of the lens. An error there would not show as a disagreement.

Made-up recordings with the same movement and a known answer (simulated), limit 3 %:

| | A | B, final form |
|---|---|---|
| 160548, f 150, k1 -0.2 | +2.3 % | +0.8 % |
| 161504, f 150, k1 -0.2 | not run | +0.7 % |
| f 110, k1 -0.35 | +0.8 % | +1.2 % |
| f 220, k1 0 | +2.9 % | +2.1 % |
| no lever arm, gyro bias and scale off | +1.2 % | not run |

All are high, so the true value may lie 1 to 2 % lower. That is inside the error given; it was not subtracted.

**What was changed after real pictures had been seen.** B's line finder failed on the real recordings twice. First its cut, set on invented lines that were too clear, left 1 to 21 of
about 740 pictures. Then it followed the light strips that cross the paving. It was repaired from what it did on the pictures, cross strips were added to the invented floor, and
the made-up cases were run again before the real ones. A's result was known by then, and so were some values of the broken B (130 to 264 px from 1 to 21 pictures). One more change, after
the last of these cases had jumped between two answers: pixels past the lens's fold are left out. Only that case was repeated.

**The separate check of k1 failed.** The k1 that lets the paving lines meet most sharply comes within 0.06 of the truth on made-up pictures. On the real ones the sharpness hardly
depends on k1 (2.22 to 2.27; made-up 2.79 to 3.26) and leans to -0.5 and -0.6. So k1 rests on way A alone, which found it within 0.04 in its made-up cases.
The handrail was not evaluated.

## What a proper recording needs (simulated, mscal's own step 1, lens f 165 and k1 -0.26)

40 pictures unless stated, contrast 3 K, optical blur 0.7 px, noise 0.08 K, stripes 0.05 K. "Off" is the largest error of the focal length over 3 or 4 repeats.

| Board (inner corners) | Square in the picture | Found | Off |
|---|---|---|---|
| **4 x 3** | 22 px | 40 of 40 | **0.3 %** |
| 5 x 4 | 16 px | 38 of 40 | 0.8 % |
| 5 x 4 | 12 px | about 33 of 40 used | 1.5 % |
| 5 x 4 | 8 px | about 20 of 40 used | 3.1 % |
| 7 x 5 | 10 to 12 px | about 27 of 40 used | 0.8 % |
| 7 x 5 | 6 px and less | hardly ever | no result |
| AprilGrid 4 x 3 tags | tag 24 px | never enough tags | no result |

| 4 x 3 board, 22 px | Off |
|---|---|
| 15 or 25 pictures | 0.5 % |
| Tilt up to 15 degrees only | 1.4 % |
| Blur 2 px | 1.3 % |
| Contrast 1 K / 0.5 K | 1.2 % / 2.3 % |
| Heat edge washed out, sigma 0.1 of a square | 0.9 % |
| ... 0.15 of a square | 2.2 % |
| **... 0.25 of a square** | **16.7 %** |
| Contrast 1 K, stripes 0.2 K | 11.5 % |
| Several faults together (1 K, blur 1.3, stripes 0.12 K, edge 0.15) | 16.2 %, half the pictures lost |
| The same with 2 K, stripes 0.08 K, edge 0.1 / with 4 K | 2.5 % / 1.3 % |

- **AprilGrid is not an option at 160 x 120.** The drawing is right (10 of 12 tags are read when large and clean); at 24 to 36 px a tag mostly is not read even without noise, and enlarging the picture made it worse.
- **mscal's limit for the residual (1.0 px) is loose here.** Runs with 0.4 to 1.0 px were up to 11.5 % off. Under 0.25 px the largest was 3.1 %, the middle one about 0.5 %.
- **The picture's corners.** The outermost corners lie one square inside the board, so big squares do not reach the picture's corners: with the board anywhere in the picture, `radial_coverage`
  fails (85 to 90 of 103 px) although the focal length is right. With every second picture from further away and pushed into a corner of the picture: 92 to 101 px, focal length within 1.1 %, still a miss.
  With the area of use declared as 90 px (all but the outermost corners) all 15 of these would meet the check (calculated from the reach, not run).
- **Not simulated:** a board that is not flat, a square size that is wrong, focus at a short distance, smear of a board in motion, a changing temperature.

## Taking such pictures in

mscal divides 16-bit pictures by 256, so 3 K become one grey level: **no board is found, in 8 of 8 made-up recordings.** Trial: `rosbag2_camera_imu.py` 1.7, `--stretch TOPIC`. Each picture is
turned into 8 bit by a straight line of its own, so no edge moves; `stretch.csv` keeps both ends. Test on a made-up bag: no board as stored, found with the option, focal length within 1 %, stored values
come back. Tried on the real 160548: 2705 pictures in 4 s, 8.8 stored steps per grey level. The live path and the capture window do not have it.
