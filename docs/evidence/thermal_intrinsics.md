# The thermal camera's lens: from recordings without a board, and what a proper recording needs

2026-12-31. Plan and rule, written before the runs: `thermal_intrinsics_plan.md`. Scripts: `research/thermal/`. Recordings of 2026-12-24,
160548 and 161504, 160 x 120 pixels. No data sheet was looked at; the camera model is not known.

## Bottom line

- **Without a board only a rough value: focal length about 165 pixels, +-8 (5 %), more likely lower than higher.** Horizontal field of view about 55 degrees.
- **By the rule written before, this counts as "not known":** the two ways agree, but one of them missed its made-up test in one of seven cases (3.7 % off, limit 3 %).
- **Barrel distortion: probably there, k1 about -0.26, from one way only, not confirmed.** Not from this data: the middle of the picture, tangential terms.
- Nothing here is to be adopted. It can serve as a start value.
- **With the right recording mscal's step 1 can calibrate this camera** (simulated): focal length within 0.6 %, acceptance passed in 9 of 9. The recipe is below.

## Without a board (measured on the real recordings)

| Way | 160548 | 161504 | Mean and its error by the plan |
|---|---|---|---|
| A. Turning: points above the horizon against the gyro | 165.0 | 165.5 | 165.3 +- 2.7 |
| B. Paving: where the lines meet, against the heading | 165.5 | 163.7 | 164.6 +- 5.1 |
| C. Two line families at a right angle | not run | not run | open |

- **B is not independent of A in the distortion:** these values use A's k1. With k1 = 0, B gives 161.0 and 160.3; with -0.5, 165.4 and 164.4.
- **Error by the plan:** scatter over blocks (A 0.3, B 1.0 and 0.7), half the difference of the recordings, lens share: A 2.6 (camera up to 0.5 m ahead of or behind the IMU);
  B 4.5 (k1 between -0.5 and 0) and up to 2 (middle +-8 px).
- **What that error leaves out, all in one direction (f too high):**
  - Both ways came out high on made-up recordings: A by 1.9 % on average (without gyro scale faults of 1 % low or more), B by 1.4 % (below).
  - The gyro may read low: the navigation's heading turned 1.010 times (160548) and 1.025 times (161504, unreliable) as far as the gyro. Both ways share the gyro; each per cent it reads low makes f a per cent too high.
  - Hence +-8 px and "more likely lower". Judged, not calculated.
- **Trend in A:** f rises with the picture column, 166.2 to 167.9 and 165.9 to 168.2, against a block scatter of 0.3. By the plan a trend is a bias: about 1 %. The other trends are smaller.
- **Time offset: a picture's stamp is later than the gyro's stamp for the same motion,** by 166 ms (160548) and 192 ms (161504) by way A, 163 to 172 and 180 to 193 ms by way B.
  - Why the two differ by 26 ms: the IMU's stamps fall behind the time they are received, by about 27 ms in 1000 s, steadily through both recordings (-41 to -46 ms, then -57 to -73 ms; measured), while
    the pictures' stamps stay at -63.8 ms. Between the two recordings that makes 22 ms. *Guess: it is the cause of most of the 26 ms, the IMU's clock running a little slow.* The other 4 ms are not explained.
  - So one fixed offset is not right for a long recording; here one was used for each.

Made-up recordings with the same movement and a known answer (simulated), limit 3 %:

| Way A | Off | Way B, final form | Off |
|---|---|---|---|
| f 150, k1 -0.2 | +2.3 % | f 150, k1 -0.2 | +0.8 % |
| f 110, k1 -0.35 | +0.8 % | f 110, k1 -0.35 | +1.2 % |
| f 220, k1 0 | +2.9 % | f 220, k1 0 | +2.1 % |
| f 150, no lever arm, gyro 1 % high and wandering 0.2 deg/s | +0.1 % | f 150, gyro 1 % high and wandering 0.2 deg/s | +2.3 % |
| **f 150, another scene** | **+3.7 %** | f 150, the other recording | +0.7 % |
| f 165, k1 -0.26, 160548 | +1.1 % | | |
| f 165, k1 -0.26, 161504 | +2.4 % | | |
| the last again, gyro 1 % low and wandering 0.1 deg/s | +3.7 % | | |
| "another scene" again, gyro 2.5 % low | +6.4 % | | |

The last three cases without a gyro scale fault (another scene, 160548 and 161504 at f 165) and all gyro faults were run after the real result was known. In the first version of the gyro test the fault never
reached the calculation; its +1.2 % is void. B's floor has no smear.

**What was changed after real pictures had been seen.** B's line finder failed on the real recordings twice: its cut, set on invented lines that were too clear, left 1 to 21 of about 740
pictures; then it followed the light strips that cross the paving. It was repaired from what it did on the pictures, cross strips were added to the invented floor, and the made-up cases were run
again before the real ones. A's result was known by then, and so were some values of the broken B (130 to 264 px). Later pixels past the lens's fold were left out; only the case with k1 -0.35 was repeated then.

**The separate check of k1 failed.** The k1 that lets the paving lines meet most sharply comes within 0.06 of the truth on made-up pictures. On the real ones the sharpness hardly depends on k1
and leans to -0.5 and -0.6. The handrail was not evaluated.

## Recipe for a proper recording

1. **Board:** checkerboard of 5 x 4 squares (4 x 3 inner corners), squares of 10 cm or more (table below), stiff and flat, square size measured.
2. **Heat edges:** at least 3 K between the two kinds of squares, and the edge between them no wider than about 1 cm (a tenth of a square). This decides more than anything else.
   *Reasoned, not tested:* print and paper look nearly alike to a thermal camera, so an ordinary print is not enough. Two materials do it, for instance bare aluminium tape on a matt black plate,
   with something clearly colder or warmer (open sky) mirrored in the metal. Look at the live picture first: the squares must be plain to see.
3. **Distance:** about 0.75 m (a square is then about 22 pixels) for one half of the pictures. For the other half 1.2 to 1.5 m, the board pushed into the four corners of the picture. Whole board always visible.
   *Not known:* whether this camera is sharp at 0.75 m. If not, a bigger board from further away: the distance is about 7.5 times the square.

   | Square | Board without border | Near: square 22 px | Far: square 14 to 11 px |
   |---|---|---|---|
   | 10 cm | 50 x 40 cm | 0.75 m | 1.2 to 1.5 m |
   | 15 cm | 75 x 60 cm | 1.1 m | 1.8 to 2.2 m |
   | 20 cm | 100 x 80 cm | 1.5 m | 2.4 to 3.0 m |

   Near, the board fills about two thirds of the picture's width and three quarters of its height; far, about 35 to 45 % of the width. Calculated with 165 px.
   **Is the contrast enough, on the spot:** where the viewer shows temperatures, two neighbouring squares must differ by 3 K or more *as the camera shows them* (300 stored steps, if a step is a hundredth of a kelvin).
   Surest: record ten seconds with the board held still, convert, and run `mscal detect --target <board.yaml> <folder>/mav0/cam0/data/*.png`. The board should be found in nearly every picture. If not, more contrast or sharper edges first.
4. **About 40 pictures,** each with the board held still, tilted in different directions, up to 40 degrees.
5. **Convert:** `rosbag2_camera_imu.py --bag <bag> --out <folder> --image /thermal/image_raw=cam0 --stretch /thermal/image_raw`
6. **Step 1 with an area of use of 90 pixels:** `mscal task acceptance <task> --threshold radial_coverage=90` before the run. The outermost corners of the picture are then not vouched for.
7. **Judge:** the residual should be under 0.2 px. mscal's own limit of 1.0 px is loose here: runs with 0.4 to 1.0 px were up to 11.5 % off.

## What the recipe rests on (simulated, mscal's own step 1, lens f 165 and k1 -0.26)

40 pictures, blur 0.7 px, noise 0.08 K, stripes 0.05 K, surroundings 22 K from coldest to hottest, 8-bit step exactly as in the converter, 3 repeats each.

| Board | Contrast | Focal length off | mscal's acceptance |
|---|---|---|---|
| **4 x 3 corners, 22 px, every second view at 0.65 or 0.5 of the size in a corner, area of use 90 px** | 3 K | 0.6 % | **6 of 6 passed** |
| 5 x 4 corners, 16 px, every second view at 0.75, area of use 90 px | 3 K | 0.3 % | 3 of 3 passed |
| 4 x 3 corners, anywhere in the picture | 5 K / 3 K / 1 K | 0.2 / 0.3 / 3.7 % (at 1 K half the pictures lost) | not asked |
| AprilGrid 4 x 3 tags of 32 or 40 px, no black corner squares, `upsample=2` | 3 K | 1.5 % | 6 of 6 passed, whole picture |
| The same | 1 K | 2.5 % | 5 of 6 passed |
| The same, heat edge washed out by 0.08 of a tag | 3 K | no result | - |

Earlier runs in front of milder surroundings, 4 x 3 corners, 22 px, 3 or 4 repeats: 15 or 25 pictures 0.5 %; tilt up to 15 degrees only 1.4 %; blur 2 px 1.3 %; edge washed out by 0.1 / 0.15 / **0.25** of a square
0.9 / 2.2 / **16.7 %**; 1 K with stripes of 0.2 K 11.5 %; 1 K, blur 1.3 px, stripes 0.12 K and edge 0.15 together 16.2 %. Boards with 7 x 5 corners are hardly found at 6 px a square and less.

- **Without the area of use the checkerboard misses `radial_coverage`** (92 to 101 of 103 px): its outermost corners lie one square inside the board.
- **AprilGrid works too, and covers the whole picture,** but its cells are only 4 to 5 pixels wide: it needs far sharper heat edges and is harder to make from two materials. In the usual print, with the black corner squares, it was
  not found at 24 px, in 2 of 3 runs at 32 px, in all at 40 px. *An earlier version of this page called AprilGrid unusable. That was wrong: the tag order in the drawing was not mscal's, and only one poor setting had been tried.*
- **Not simulated:** a board that is not flat, a wrong square size, focus at a short distance, smear, a changing temperature.

## Taking such pictures in

mscal divides 16-bit pictures by 256, so 3 K become one grey level: **no board is found, in 8 of 8 made-up recordings** (divided beforehand by the script; in the converter's test the program reads the 16-bit pictures itself, with the same end). Trial: `rosbag2_camera_imu.py` 1.7, `--stretch TOPIC`. Each picture is
turned into 8 bit by a straight line of its own, so no edge moves; `stretch.csv` keeps both ends. Test on a made-up bag: no board as stored, found with the option, focal length within 1 %, stored values
come back. Tried on the real 160548: 2705 pictures in 4 s, 8.8 stored steps per grey level. The live path and the capture window do not have it. That is KI-64.
