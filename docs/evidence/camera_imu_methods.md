# Camera + IMU: which methods would make the rig pass honestly (research, begun 2026-12-22)

Research on the branch `work/camimu-method`, up to 2026-12-23 00:55. **When it was written nothing of it was in the program.** Since then, by the owner's decision of 2026-12-23, "gyro attitude" is in
the program as a candidate (`camera_imu.gyro_attitude`, chosen by its name only); today's method is the default and unchanged, and no limit of it was changed. Both side by side, from the program,
with what speaks against the new one: [the comparison](camera_imu_comparison.md). The numbers below are the research's, from the Python scripts, and were not calculated again. The rig's numbers contain the corners of tags that reach outside the picture (KI-35; about 4 % of the rig's pictures). The scripts are in `research/camera_imu/`; they call the program's own functions where these exist.

**In short**

- **Method:** turning from the gyro and place from the picture makes the rig's recordings agree with each other, to about 1 to 2 cm, where today's method is decimetres apart. In a
  simulation of the recipe it is 2 mm from the truth. All three recordings still fail the turning check.
- **Recording:** the recipe, with a push forward and one to the side; even times; flat boards.
- **Open:** the focal length in use may be about 1 % too long, which would move the camera by 2 to 3 cm along its view. Nothing that is checked today would show it. Nothing is to be
  corrected for it before the ruler, the six sides and the two boards have spoken.
- **Boards:** by the pictures, the AprilGrid is bent by about 7 mm from left to right. A ruler has to confirm it.

Types of evidence: **Rig** = the owner's recordings of 2026-12-22, calculated offline (no reference exists). **Public** = EuRoC
`imu_april` and TUM-VI `calib-imu1` 1024 px against their published references. **Degraded** = the public ones made worse by a
program: pictures left out by turning speed with the rig's shares, half of the boards cut to a part, noise put on the corners.
**Simulation** = corners and IMU data calculated from an invented motion, so the right answer is known.

How it is judged, fixed before the results: degraded public data against the reference first; the undamaged public data must not get
worse; on the rig, agreement of the halves (each calculated entirely on its own) and of the recordings with each other. The tape measure
(camera at about +7, +5, -3 cm, +-2, in IMU axes) is a sanity check, not a reference.

## Results so far

| Idea | Tried on | Before -> after | Verdict |
|---|---|---|---|
| **Turning from the gyro, place from the picture** ("gyro attitude", below) | Rig 1 and 3, Public, Degraded | Rig 3: halves 666 -> 21 mm, scale 0.15 -> 0.99. Rig 1 against 3: 114 -> 9 mm. Degraded TUM-VI: 6.9 deg / 27 mm -> 0.11 deg / 6 mm | **Helps most.** TUM-VI undamaged: lever arm a little further from the reference (2.9 -> 3.6 mm with the published intrinsics, 1.4 -> 2.5 with mscal's own) |
| **Joint fit on the corners** (`refine = ceres`, exists) | Rig 1 to 3, Public, Degraded | Halves 666 -> 17 mm and 219 -> 10 mm; rig 1 and 3 within 4 mm of each other. Degraded: 0.09 deg / 5 mm (TUM-VI), 0.16 deg / 8 mm (EuRoC) | **Helps as much, but breaks on uneven times**: rig 2 by arrival gives 49 cm and does not settle, from a good start too; by the camera's stamps it is right |
| Bridging the pictures lost to blur | Rig 1 and 3, Degraded | without it, degraded TUM-VI goes from 0.11 deg / 5 mm back to 2.4 deg / 25 mm; rig 1 moves by 20 mm, rig 3 by 8 | **Needed**; part of "gyro attitude" |
| **IMU timed by counting its samples** (its stamps stand still) | Rig 1 | halves 11.7 -> 5.0 mm, 0.72 -> 0.12 ms; attitude noise halved | **Helps**; only where no sample is lost |
| Camera by its stamps although they jump once | Rig 2, up to the jump | scale 0.99 / 1.04 -> 1.00 / 1.02, noise a quarter less; halves 9 -> 12 mm; the joint fit works only so | **Helps** |
| Gravity check of recording 3 | Rig 3 | 9.99 -> 9.77 with either method | not a problem of its own: the same rotation errors |
| A minimum number of corners | Rig 3, EuRoC | 40 and 60: no change. 100: halves on rig 3 21 -> 49 mm | **not needed** with "gyro attitude" |
| Search settings for blurred pictures | 40 lost pictures each of rig 1 and 3, then all of rig 3 | Rig 3: 26 of 40 found when corners are not separated; rig 1: 15 of 40 at half size | **Does not help the result**: the 136 added pictures are off by 1.4 deg (usual: 0.3), halves 21 -> 22 mm |
| Leaving out or weighing down blurred pictures, by gyro x exposure | Rig 1 and 3, EuRoC (exposure assumed: 15, 2.5 and 5 ms) | weighed down: halves on rig 3 21 -> 24 mm, on rig 1 5 -> 8. Over 4 px left out: rig 3 20 mm, rig 1 34 mm | **Does not help** |
| **The recipe of `docs/guide/collect.md`**, both methods | Simulation, 6 sessions | today 26 mm from the truth, gyro attitude 1.8 mm (worst 3) | **Recipe and new method fit together**, see below. The simulation is too hard on today's method: its pictures err independently, the rig's do not ([comparison](camera_imu_comparison.md)) |
| **Focal length and board size as two more unknowns** | Simulation; Rig (a lead) | either or both wrong by 1 %: lever arm up to 27 mm off -> 2.4 mm | **Helps, but only with a push forward and one to the side.** Focal length alone can make it worse, see below |
| The least error the integrated gyro is given (0.02 deg, 2 mm/s) | chosen on 6 simulated sessions, then Public and Rig | Simulation: worst 4.9 -> 2.6 mm. EuRoC 0.185 -> 0.162 deg, TUM-VI 3.6 -> 4.8 mm, halves on rig 3 21 -> 17, on rig 1 5.0 -> 5.4 mm | small; needed in principle. The tables below are without it |
| **The board's shape as an unknown in the intrinsics** | Rig 3 and the recording of 2026-12-16; EuRoC as control | AprilGrid: fx 2185 to 2294 -> 2397 to 2403 px, corner error halved, also in recordings that had no part in it. EuRoC: 0.8 % further from the published value | **Helps to find a bent board**; for the focal length good to about 1 % only |
| Stated uncertainty as the measure of "enough" | windows of Rig 1 and Public | see below | promising, needs a margin of about 3 |
| Weighing each place by its uncertainty | Rig 3, Public | halves on rig 3 20 -> 21 mm, on TUM-VI 8 -> 6 mm | hardly matters |
| Scale fitted the other way round (KI-20) | Rig 1 and 3, Public | with "gyro attitude" both ways agree: 0.99 / 0.99 and 1.00 / 1.02 | **not needed**: the scale was a symptom |
| Longer or shorter window (0.25 to 2 s) | Rig 3, Public | 0.25 and 0.5 s alike, 2 s worse | keep 0.5 s |

What this does **not** say: that the rig's recordings pass. They still fail `rotational_excitation`, and recording 1 `correlation_peak`;
recording 3's halves are at 21 mm with one method and 17 mm with the other, at a limit of 20.

## What needs a change of method, and what needs a different recording

**Method only.** Works on recordings as they are:

- turning from the gyro tied to all pictures at once, the place from the picture with that turning held;
- bridging the pictures lost in fast swings (part of the same);
- timing an IMU whose stamps stand still by counting its samples, where none is lost;
- an uncertainty that groups neighbouring pictures; checks that fit the new method.

**Recorded or collected differently.** No calculation makes up for these:

- **Even times.** The joint fit breaks on arrival times (rig 2: 49 cm). Stamps that run and do not jump, for camera and IMU.
- **The focal length.** 0.5 % moves the camera by 11 mm, and no check of today sees it. Nothing that is
  checked today shows it (simulation: 24 mm off, halves at 3 mm, scale 0.99). What shows it: below.
- **A push towards the board and away, and one to the side.** Without the first neither distance nor focal length can be told; without the second a wrong
  focal length and a wrong board size look the same (simulation).
- **The board's true size.** A ruler gives it.
- **Flat boards.** See "What bends the focal length".
- **Exposure of each picture.** Not kept today; a stamp at the start of an exposure that changes moves the time. Not measured here how much.
- **Turning.** All three recordings stay below 0.20 rad/s. Whether that limit fits the new method is a question for the discussion.

## The focal length: a lead, not proven

A wrong focal length stretches distances along the view only, so the IMU can see it when the rig moves towards the board and away. The fit
gets one more unknown for that. Positive: the focal length in use is too long.

| | found | halves | control: 2 % put in |
|---|---|---|---|
| Rig 3 (1.7 to 2.9 m from the board) | +1.19 +- 0.16 % | +1.18 / +1.30 | +3.14 %, so 1.95 of the 2 recovered |
| Rig 1 | +0.99 +- 0.84 % | +0.59 / +1.08 | |
| Rig 2 | +1.60 +- 1.44 % | +1.42 / +1.70 | |
| EuRoC | -0.14 +- 0.77 % | +0.18 / -1.51 | +1.35 %: recovered in part |
| TUM-VI (0.4 to 0.7 m) | +0.29 +- 0.21 % | +0.35 / +0.30 | -0.31 %: **not** recovered |

- All 18 variants on the rig (best clocks, windows of 0.25 to 1 s, from 12 or 100 corners) are positive, +0.35 to +1.93 %. If true, the camera is at
  about +8 cm along the view and not +5.7. The tape measure (+7 +-2) allows both.
- **Three causes look alike**, and each has its own remedy:
  1. the focal length;
  2. the accelerometer's scale on x, because the view runs along the IMU's x axis. Its fit gives -0.3 +- 1.4 % on rig 3: open;
  3. **the AprilGrid printed smaller than stated.** That stretches all distances, but with movement mostly along the view it looks the same.
- Focal length and board size together, window 0.5 s: rig 3 focal +1.15 +- 0.17 %, size +0.23 +- 0.40 % (correlation -0.29, it also moved to the side); rig 1 +1.00 +- 0.55 %,
  size +0.06 +- 0.37 %. This speaks for 1 or 2 rather than 3, but weakly: the stated uncertainties are known to be too small (below). With the least error for the gyro the focal value goes to +1.34 and +2.02 %: the size of the lead is not firm.
- **So no result is to be corrected by it yet.** If the board is the cause, correcting the focal length makes a good result wrong by 24 mm (simulation).
- The control fails on TUM-VI, so the test needs enough movement along the view.
- The intrinsics themselves: from one checkerboard recording of 2026-12-11, different choices of pictures give fx from 2412 to 2424 px, a spread of 0.5 %.
  Each states 0.05 to 0.08 %. The stated uncertainty is too small by several times.
- The pictures of the camera + IMU recordings alone cannot tell: they prefer +3.5 to +15 %, which is not credible. Their boards are hardly tilted, mostly under 15 deg.

**The lens is locked and was not refocused or changed since 2026-12-11** (owner's statement, 2026-12-22). The pictures agree: at the same distance the edges of the
AprilGrid's tags are equally wide on all days (Rig, sharpest 5 %; middle in brackets). A moved lens is unlikely, not impossible: how much blur 1.2 % would give
depends on the aperture, which is not known here.

| tag in the picture | 2026-12-11 | 2026-12-16 | 2026-12-22, rig 3 |
|---|---|---|---|
| 110 to 140 px, about 1.3 m | 5.2 px (6.3) | 5.4 px (6.3) | none |
| 75 to 90 px, about 1.9 m | none | 4.6 px (5.2) | 4.5 px (4.9) |

That leaves, besides the three causes above, what can make the focal length itself wrong: a checkerboard that is not flat, and the spread of the calibration. The value
in use, 2424 px, is the upper end of that spread. Its lower end would explain 0.5 % of the 1.2, not all.

**Which rig results depend on the intrinsics of 2026-12-11?** All calculated again with a focal length 1.2 % shorter (gyro attitude; rig 1 by counting):

| | as used | 1.2 % shorter |
|---|---|---|
| Rig 1: halves, scale, gravity | 5.0 mm, 1.000, 9.774 | 4.6 mm, 0.999, 9.774 |
| Rig 3: halves, scale, gravity | 20.9 mm, 0.987, 9.774 | 20.7 mm, 0.998, 9.773 |
| Rig 1 against rig 3 | 10.7 mm, 0.35 deg | 11.1 mm, 0.37 deg |
| Today's method: scale, turning, rig 1 / rig 3 | 0.15 / 0.15, 0.107 / 0.119 | 0.15 / 0.15, 0.106 / 0.122 |
| **Camera along the view**, rig 1 / rig 3 | **+5.6 / +5.7 cm** | **+7.9 / +8.4 cm** |

So the comparison of the methods and why the recordings fail do not depend on it; nor do the time shift (same to 0.01 ms) and the rotation (0.02 to 0.06 deg). The
camera's place along the view does, and with it the agreement with the tape measure there. Public data and simulation do not use these intrinsics' correctness.

What to do, in this order:

1. **Ruler, a few minutes, no recording.** The AprilGrid from the outer edge of the first tag to that of the last is 6 x 66 + 5 x 20 = 496 mm, both ways; 1.2 % is 6 mm.
   The checkerboard: is its middle hollow?
2. **Step 2 by the recipe, with the push to the side.** Tells the board's size from the other two.
3. **The six sides, 3 min.** Tells the accelerometer from the focal length.
4. **The two boards.** Only this says what the right focal length is.

### Two more things looked at (2026-12-22, from `aprilgrid_half_pixel.md` on the branch `work/half-pixel`)

**The AprilGrid's corners cannot be the cause (calculated, not measured).** All corners off by half a pixel to one side move the board to the side, by the same angle
everywhere; no distance along the view changes. If every tag were found too small by 0.5 px on each side, for want of refinement, the path along the view would change by
0.10 to 0.17 % (from 1.7 to 2.9 m away). 1.2 % needs 5.9 to 3.4 px, where the corners fit within about 0.6 px. Corners that are not refined can add noise
to the turning, and that is one of the reasons why today's method fails; how much was not measured.

**The AprilGrid gives another focal length than the checkerboard, and the difference is large.** Stored results of this camera: checkerboard 2424 px (in use), AprilGrid
2202 px (2026-12-16) and 2137 px (2026-12-11), so 9 to 12 % less. Today's camera + IMU pictures prefer 3.5 to 15 % less as well. Above that is called not credible because
the board was hardly tilted. But it is the same direction each time, so chance alone is a poor explanation.

**The cause, as far as the pictures tell: the AprilGrid is bent, its middle high** (Rig, replay). Focal length and the board's shape (a smooth bend across, along and twisted,
and the size of the tags against their distance) fitted together on 24 to 30 pictures at a time, two sets each:

| Recording | flat board: fx, corner error | free shape: fx, corner error | with tag size: fx, corner error | edges behind the middle, across / along |
|---|---|---|---|---|
| 2026-12-16 | 2294 px, 0.94 px | 2386 px, 0.58 px | **2403 px**, 0.39 to 0.42 px | 6.5 / 3.0 mm |
| 2026-12-22, rig 3 | 2185 px, 0.68 px | 2400 px, 0.62 px | **2397 px**, 0.43 to 0.46 px | 6.7 to 7.0 / 2.0 to 2.3 mm |
| EuRoC, control (published 458.7) | 459.1 px, 0.47 px | 462.2 px, 0.47 px | 462.3 px, 0.45 px | 1.1 / 0.8 mm |

- **Tested on recordings that had no part in it:** the shape of 2026-12-16 lowers today's corner errors from 0.58 to 0.37 px (rig 3) and from 0.45 to 0.26 px (rig 1).
- The simulation agrees: a middle that is high makes fx too short, by about 1 % for each mm; by 4 to 8 % for 5 mm, the more the less the board is tilted.
- The boards were hardly tilted: half of the pictures below 8 deg, at most 1 % above 25 deg.
- **So the 9 to 12 % are mostly explained.** What is left is 2397 to 2403 px against 2424 in use: **0.9 to 1.1 % less, the same way and size as the IMU's lead (1.2 %)**, from other data.
  Two signs instead of one, still not a proof: on EuRoC the free shape moves fx by 0.8 %, so this way is not better than about 1 %.
- **Camera + IMU with the bent shape** (taken from 2026-12-16): gyro attitude hardly moves, the camera stays at +5.6, +6.0, -1.2 cm (rig 3) and +5.6, +5.2, -1.7 (rig 1), halves 21 -> 22 and
  5.0 -> 5.2 mm. The lead on rig 3 stays at +1.19 %, on rig 1 it goes from +0.94 to +0.69 +- 0.5 %. The bend is therefore not the cause of the lead. With 2395 px instead of 2424 the lead on
  rig 3 is gone (+0.01 %), its scale is 0.999, and the camera is at +8.4 cm along the view. Today's method gains (halves 671 -> 373 and 218 -> 107 mm, scale 0.15 -> 0.26) and still fails.
- The tags come out 0.6 to 1.0 % small against their distance. EuRoC shows 0.5 % too, so most of it is probably how corners are found, not the print.

- **Second opinion** (`docs/evidence/two_boards.md` on main, another session, the pictures of 2026-12-11): 6.7 mm across and 2.6 mm along, the three days within 1 mm. Its control:
  boards of EuRoC come out up to 2.5 mm bent. So only the bend **across** is well supported; 2 to 3 mm along is within what this way may invent.

**What follows:** the AprilGrid is to be made flat before it is used for intrinsics, and until then none of its focal lengths is to be adopted. A ruler across its middle should show gaps of about
6 mm at both sides; that is the check of all this. The board's shape as an unknown in the program would show such a board by itself: worth a place among the proposals.

### What bends the focal length (Simulation)

A full intrinsics fit on 18 pictures; 0.5 px of noise for the spread, 0.05 px for the effect of the bow. The board is bowed like a cylinder, its middle
further from the camera than its edges. A middle that is nearer gives the same with the other sign. Every picture shows the whole checkerboard, as our search needs that.

| board | pictures | fx spread by noise | bow 0.5 mm | bow 2 mm |
|---|---|---|---|---|
| Checkerboard 9x8, 60 mm | 1.5 and 2.5 m, tilt 35 deg | 0.13 % | +0.39 % | +1.56 % |
| | 1.5 and 2.5 m, tilt 10 deg | 0.49 % | +0.48 % | +1.91 % |
| | 2.5 m only, tilt 35 deg | 0.26 % | | +2.52 % |
| | 1.8 and 3 m, tilt 35 deg | 0.19 % | | +1.93 % |
| AprilGrid 6x6, 66 mm | 1.5 and 2.5 m, tilt 35 deg | 0.10 % | +0.33 % | +1.32 % |
| | 1.5 and 2.5 m, tilt 10 deg | 0.10 % | +0.37 % | +1.51 % |
| | 2.5 m only, tilt 35 deg | 0.20 % | | +1.98 % |
| | 1.8 and 3 m, tilt 35 deg | 0.12 % | | +1.54 % |

- **A checkerboard whose middle is hollow by less than 2 mm would explain the whole lead.** The rig's intrinsics come from that board.
  *Added 2027-01-01:* the owner's straight edge says that its short edges lie a little back, so its middle is not hollow and this explanation falls away ([result](board_bend_result.md)). The lead itself
  rests on other things and stays open.
- More tilt lowers the noise, not the effect of a bow. Only a flat board, or a second one that is bent differently, shows it.
- A board printed a little too large or small everywhere does **not** change fx, so comparing two boards does not show it. It changes all distances in camera + IMU: cause 3 above.

The script is `research/camera_imu/e21_two_boards.py`, called with the board, the bend in mm and the two distances (2.5 2.5 for one distance only).

### Two boards, compared fairly

1. **Ruler first.** Across both diagonals and the middle: a gap over 0.5 mm, and the board is fixed to something stiff first. Note the gap, and whether the middle is
   hollow or high. Measure the pattern: 496 mm for the AprilGrid; 480 x 420 mm from the first to the last inner corner of the checkerboard.
2. **The rig stands still on a table, the board moves,** the same for both. Marks on the floor at 1.5 m and 2.5 m (nearer, the checkerboard does not fit). At each mark 9 holds of
   a second: straight, then tilted by about 35 deg to the left, right, up, down and the four diagonals. The board goes to the middle and towards each corner in turn,
   **always whole in the picture**. Hold it at its edges, and do not press on it.
   More holds at 2.5 m may be added, but the tilted ones at 1.5 m stay: with 2.5 m alone the noise in fx is about twice as large and a bend does 1.5 to 1.6 times the harm
   (table above). The rig's pictures are blurred a little more when near (2.3 against 2.0 px); that is expected to cost less than the near pictures bring.
3. **Each board by itself,** as a calibration of its own. Lens and exposure are not touched in between.
4. **The AprilGrid a second time.** What two runs of one board differ by is what a difference between the boards has to exceed. Expected
   0.1 to 0.2 %; clearly more than that between the boards means that one of them is not flat, or the lens moved.

### The rig at rest on six sides

Settles whether the accelerometer's scale is the cause instead.

- **How.** A recording of its own, not part of step 2 (rest lowers the turning there). The page will say NOT ENOUGH; that is right, nothing is computed
  from it. IMU on for 10 min before. The rig **lies on something**, not in the hand: camera level, upside down, on its left, on its right, looking **straight
  up**, looking **straight down**, then the first side again. **15 s each**, about 3 min in all. It may lean by up to 10 deg. No board is needed.
- **What is calculated.** The mean acceleration of the middle 10 s of each side, `a`. Unknown: a scale `s` and a zero error `b` for each of the three
  axes. Each side gives one equation, |(a - b) / s| = g, with the local g from latitude and height. The camera looking up and down gives the axis that matters (x).
- **How long is needed.** For the noise 1 s would do (measured at rest on the rig: 0.003 m/s2 for each sample). The rest is for settling and to see that nothing moves.
- **How good (Simulation).** The scale of x to 0.02 % usually, 0.1 % with a drift of 10 mm/s2 and axes 0.5 deg off. 0.3 % is needed. Up and down alone
  would not do: with 10 deg of lean 1 time in 20 it is off by 1 %.
- **Its own check.** Six equations for six unknowns leave none over. The repeated first side shows the drift: with the scales and zero errors of the six, its length must be
  g within 0.01 m/s2, or it is done again. The readings themselves may differ, as the rig leans a little differently.
- **The command:** `python3 research/camera_imu/six_sides.py RECORDING`. It finds the sides by itself, reads only the IMU's file, writes nothing, and says USABLE or
  NOT USABLE and why. Tried on simulated recordings in the page's format: a scale of -1.2 % found within 0.02 % usually, 0.04 % at most, in 20 of 20;
  a missing side, no repeat, 4 s for each side and a strong drift are refused. Rig 3 is refused too, as it should be. Not tried on a real recording of six sides.
- **The IMU's stamps do not matter here,** and neither does GPS time or a lost sample: only means over 10 s are used. The time of arrival is enough.

## The recipe in the simulation

Motion, losses and turning speed after the simulation of the session that wrote the recipe (2.5 m, 120 s, circle 10 s, tilt 7 s with a push).
Different here: corners are made from the true motion and both methods get the same ones, half of the boards are seen in part, and each picture has
a smooth error of its own that gives the turning error of the rig (0.28 deg). Truth: +7, +5, -3 cm. Six sessions each; middle, worst in brackets.

| push | losses of | focal length put in | today | gyro attitude | its halves, scale | found | lever arm with it |
|---|---|---|---|---|---|---|---|
| +-20 cm, 0.45 Hz | rig 3 | right | 26 mm (36) | **1.8 mm (3)** | 3 mm, 1.00 | +0.06 % (-0.02 to +0.09) | 2.5 mm (3) |
| +-20 cm, 0.45 Hz | rig 3 | 1 % too long | 68 mm (77) | 24 mm (26) | 3 mm, 0.99 | **+1.05 %** (+0.97 to +1.07) | **2.5 mm (3)** |
| +-20 cm, 0.45 Hz | rig 1 | 1 % too long | 68 mm (102) | 24 mm (25) | 3 mm, 0.99 | +1.06 % (+0.99 to +1.21) | 3.7 mm (7) |
| +-50 cm, 0.25 Hz | rig 3 | right | 28 mm (39) | 1.8 mm (3) | 3 mm, 1.00 | +0.02 % (-0.04 to +0.14) | 2.5 mm (6) |
| +-50 cm, 0.25 Hz | rig 3 | 1 % too long | 70 mm (80) | 24 mm (26) | 3 mm, 0.99 | +1.01 % (+0.95 to +1.13) | 2.5 mm (6) |
| +-50 cm, 0.25 Hz | rig 1 | 1 % too long | 68 mm (105) | 24 mm (25) | 3 mm, 0.99 | +1.07 % (+0.87 to +1.21) | 4.3 mm (7) |
| none | rig 3 | 1 % too long | 68 mm (77) | 24 mm (26) | 3 mm, 0.97 | +2.43 % (+1.61 to +2.97) | 37 mm (51) |

- **Moving by 1 m**, asked for here earlier, brings nothing more than the recipe's push: what counts is how sharply the direction changes.
- **A wrong focal length passes unseen.** 24 mm off, with halves of 3 mm and a scale of 0.99.
- Without a push the unknown makes the result worse. Its stated uncertainty tells: 1.6 % there, 0.15 % with a push.

**But a board of the wrong size gives the same picture.** Sessions of their own, four each (the first row five), push +-20 cm. "Board -1 %": 1 % smaller than stated.

| push to the side | losses of | wrong | gyro attitude | with focal length | with focal length and size | found: focal, size | correlation |
|---|---|---|---|---|---|---|---|
| none | rig 3 | board -1 % | 1.4 mm (2) | **24 mm (24)** | 12 mm (29) | +0.04 +-1.23, +0.98 +-1.23 % | -1.00 |
| +-10 cm | rig 3 | board -1 % | 1.9 mm (3) | 23 mm (25) | 2.2 mm (6) | +0.06 +-0.26, +0.93 +-0.20 % | -0.90 |
| +-20 cm | rig 3 | board -1 % | 1.9 mm (3) | 21 mm (23) | **2.4 mm (3)** | -0.01 +-0.19, +0.95 +-0.11 % | -0.72 |
| +-20 cm | rig 3 | focal +1 % | 24 mm (24) | 1.9 mm (2) | **2.4 mm (3)** | +0.98 +-0.19, -0.05 +-0.11 % | -0.72 |
| +-20 cm | rig 3 | both | 27 mm (27) | 21 mm (23) | **2.4 mm (3)** | +0.97 +-0.19, +0.95 +-0.11 % | -0.72 |
| +-20 cm | rig 3 | nothing | 1.6 mm (2) | 1.9 mm (2) | 2.4 mm (3) | -0.01 +-0.19, -0.05 +-0.11 % | -0.72 |
| +-20 cm | rig 1 | focal +1 % | 24 mm (24) | 2.5 mm (4) | 2.5 mm (4) | +0.94 +-0.20, -0.02 +-0.12 % | -0.66 |

- **The recipe should get a push to the side as well**, 20 cm each way, during the tilting and at another pace than the one forward. Both unknowns are then
  always fitted together, never the focal length alone.
- A board of the wrong size by 1 % does little harm to the lever arm by itself. The scale is then 0.99, which passes.
- An accelerometer scale on x still looks like the focal length. Reading 1.2 % too little, it gives focal +1.14 +- 0.20 % and size -0.02 %; the lever arm is 2.6 mm (4) off
  without the unknowns and 30 mm (32) with them. Only the six sides tell those two apart, so the six sides come before any correction.

- Today's time shift came out 2 to 4 ms wrong in the three sessions looked at, that of gyro attitude within 0.1 ms.
- **Limits.** The picture errors are independent from one picture to the next; on the rig they are not, and that flatters gyro attitude. The least error for the gyro
  was chosen on sessions of the same kind, partly the same ones (1 to 5). No rolling shutter, no uneven times, no lost IMU data, no bent board, no scale error of the accelerometer. It says that the method can do it, **not
  that the rig will reach 2 mm**. Nobody has tried the recipe on the rig.

Found with it: the method gave the integrated gyro no error of its own. On perfect data it was then off by up to 0.09 deg and 3 mm. Coning (the axis
turning between two samples) is now included, and a least error of 0.02 deg and 2 mm/s can be set.

## Why the recordings failed: the picture's turning error does the damage twice

At 2 m, with this long lens, a board seen in part gives a rotation that is off by some tenths of a degree. In the fit

1. gravity is turned by that angle: 0.5 deg over 0.5 s looks like 4 cm/s, as much as the whole residual;
2. the camera's place is worked out through the same rotation: 0.5 deg at 2 m is 17 mm.

**KI-20 spoils the check, not the lever arm.** The lever arm that is reported comes from a fit with the scale held at 1
(`camera_imu_full.cpp`, `lever`; the scale is from a second fit, `with_scale`). Mending only the scale would have made the check
pass and left the lever arm wrong.

## "Gyro attitude"

How to build it, should that be decided: [`camera_imu_gyro_attitude_handover.md`](camera_imu_gyro_attitude_handover.md).

1. The gyro is integrated over stretches of 10 s. Every picture's rotation is compared with it, weighed by its own uncertainty: one
   R_cam_imu, one bias, one time shift, one free attitude per stretch. A swing whose pictures are lost still counts by the pictures before and after.
2. With that attitude held, the camera's place is solved again from the corners: 3 unknowns instead of 6.
3. The lever arm from pre-integration as today.

Which part does it (Rig 3): with step 1 alone the scale is already 0.99, but the camera is at +0.7, +5.1, -2.0 cm. Step 2 brings it to
+5.7, +6.1, -1.2.

| | today | gyro attitude | joint fit |
|---|---|---|---|
| EuRoC, from the reference | 0.309 deg, 9.4 mm | 0.185 deg, 6.0 mm | 0.018 deg, 5.4 mm |
| EuRoC, halves | 9.5 mm | 1.8 mm | 11.2 mm |
| TUM-VI, from the reference | 0.068 deg, 2.9 mm | 0.061 deg, 3.6 mm | 0.081 deg, 2.3 mm |
| TUM-VI, halves | 7.3 mm | 5.8 mm | 2.1 mm |
| Rig 3, halves | 666 mm | 21.3 mm | 17.3 mm |
| Rig 3, camera in IMU axes, cm | +2.0, +8.1, -1.6 | +5.7, +6.1, -1.2 | +5.6, +4.9, -1.1 |
| Rig 1, halves | 219 mm | 11.7 mm | 9.6 mm |
| Rig 1, camera in IMU axes, cm | -8.7, +4.0, -0.5 | +5.2, +5.4, -1.4 | +5.8, +4.9, -1.4 |

EuRoC and TUM-VI here with their published intrinsics.

Degraded, distance from the reference, middle of the seeds:

| | seeds | today | gyro attitude |
|---|---|---|---|
| EuRoC, losses of rig 1 | 3 | 1.21 deg, 10.8 mm | 0.20 deg, 6.0 mm |
| EuRoC, losses of rig 3 | 3 | 0.83 deg, 13.9 mm | 0.24 deg, 5.7 mm |
| EuRoC, no losses, half of the boards in part | 3 | 0.31 deg, 6.2 mm | 0.18 deg, 6.6 mm |
| TUM-VI, losses of rig 1 | 3 | 0.16 deg, 3.2 mm | 0.06 deg, 4.1 mm |
| TUM-VI, the same, 1.5 px of noise | 2 | 2.54 deg, 5.1 mm | 0.07 deg, 3.4 mm |
| TUM-VI, the same, 4 px of noise (correlation 0.74 to 0.81, like rig 1) | 2 | 6.86 deg, 27.3 mm | 0.11 deg, 5.7 mm |

The degraded sets do not show the rig's scale of 0.15 (0.93 at the lowest). They have a wider view and more turning, so they are not quite as bad.

## The three recordings against each other (Rig)

| | camera in IMU axes, cm | halves | |
|---|---|---|---|
| Rig 1, IMU by counting, gyro attitude | +5.6, +5.2, -1.7 | 5.0 mm | |
| Rig 2, camera by stamps, gyro attitude | +6.0, +5.4, -1.9 | 12.2 mm | |
| Rig 3, gyro attitude | +5.7, +6.1, -1.2 | 21.3 mm | |
| Rig 1, IMU by arrival, joint fit | +5.8, +4.9, -1.4 | 9.6 mm | 0.37 deg, 3.6 mm from rig 3 |
| Rig 2, camera by stamps, joint fit | +5.9, +4.8, -1.2 | not calculated | 0.14 deg, 3.1 mm from rig 3 |
| Rig 3, joint fit | +5.6, +4.9, -1.1 | 17.3 mm | |

They were made with the same camera, board and intrinsics: what is wrong in those is wrong in all three.

## Is the stated uncertainty true?

Windows of 10 to 40 s against the result of the whole recording (which contains the window, so the true distance is somewhat larger).
True divided by stated, middle:

| | rotation, plain | rotation, neighbours grouped by 1 s | lever arm |
|---|---|---|---|
| EuRoC, 15 s | 3.7 | 1.6 | 1.2 |
| TUM-VI, 10 s | 3.4 | 2.2 | 0.9 |
| Rig 1, 40 s | 4.2 | 1.8 | 2.6 |

On rig 1 windows with a stated lever arm of 2 to 4 mm were off by 9 mm, 4 to 8 mm by 16, over 16 mm by 38. The order is right (rank
correlation 0.75; the weakest turning gives 0.58). On the public data, where all windows are good, neither orders them well. Rest does not lower this measure.

## Open doubts

- **The uncertainty it states is too small.** Rig 1 and 3 differ by 9 mm and 0.38 deg where about 1 to 2 mm and 0.06 deg are stated.
- EuRoC's time shift comes out at -0.42 ms, where the joint fit gives -0.02 and about 0 is expected.
- Rig: the intrinsics (fx, cx, cy) may move all methods the same way, which agreement cannot show.
- 8 px of image centre move the camera by 5 mm and 0.1 to 0.2 deg. Nothing shows it.
- `trajectory_scale`, turning and correlation are measured on the old way's pairs. A new method needs checks of its own.
- TUM-VI does not gain: a wide view of a near board gives good poses without help. The gain is for long lenses and lost pictures.

## Why the joint fit was called "mixed" in 2026-10

`docs/evidence/camera_imu.md` left `refine = ceres` as an option: a little worse on TUM-VI, on EuRoC dependent on the intrinsics. Seen again here:
with the published intrinsics it is the closest of all on EuRoC (0.018 deg). It trusts intrinsics and times fully, so it is best where both are right and
breaks where the times are not (rig 2). Its IMU links have no protection against outliers; that is the first thing to add.

## Proposals

What it would take, and what would change for results that exist. Sizes are for the work, tests and evidence included. **State on 2026-12-23:** 1 is built, as an algorithm of its own beside today's and
not as a new version of it. Of 2, that method says it as information without a limit; today's method does not say it. The others were not built with it.

| | To build | Existing results |
|---|---|---|
| **1. Gyro attitude as a method of its own** | middle: one estimator beside today's, a new version of `camera_imu`, checks of its own, tests on synthetic and public data | none changes by itself; recordings can be calculated again. The rig's three move by centimetres |
| **2. Focal length and board size as an advisory check**, never a correction | small once 1 is there: say it when one is off by more than its uncertainty, and only when the movement tells them apart | results that pass today may get a warning |
| **3. IMU timed by counting its samples** when its stamps stand still and none is lost | small, in the reading of the times | only those recordings |
| **4. Joint fit after 1, with outlier protection** | middle | none unless chosen |
| **5. "Enough" from the stated uncertainty of 1** | middle to large: must run while collecting | what the page asks for changes |
| **7. The board's shape as a check in the intrinsics** (3 unknowns; say so when the board is bent) | small to middle | results with an AprilGrid that is bent would get a warning |
| **6. Exposure kept for each picture** | small, in the recording; the driver has to offer it | none |

**Checks for 1.** Halves (rotation, time, lever arm) and scale stay as they are. Turning would be measured from the gyro over the stretches tied down by
pictures: losses and rest do not lower it. The old correlation peak has no meaning there; the spread of picture against gyro takes its place. **The limits
are not proposed here**: they need the recordings of the recipe first. (As built, 2026-12-23: until then today's turning check and correlation peak stay and decide, and the new measures are shown
without a limit.)

**Turning measure (5).** Schneider et al. show that a still stretch adds nothing and takes nothing away when the covariance of the calibration is used.
Here: rank correlation 0.75 with the true error on rig 1, against 0.58 for the weakest turning. Stated values need a factor of about 3.

**Motion guidance.** What is published agrees with the recipe: turning about at least two axes, changing speed (Yang et al.), all axes excited, short
exposure (Kalibr). The recipe adds the push, which none of those asks for in these words, and which decides distance, focal length and, with one to the side, board size here.
Choi et al. go further and work out the next motion; that is worth it only if the recipe fails in people's hands.

## Intrinsics: read and proposed only, nothing tried except the board's bend and shape above

| Source | What it does | For us | Code, licence |
|---|---|---|---|
| AprilCal, Richardson et al. 2013 | Scores the next picture by the largest expected error over a grid of points in the picture; done when that is below what the user asks. Mostly under 1 px after 6 to 8 pictures; 16 people, mostly novices | **"Enough" in pixels at the worst place** instead of coverage bars | method to be taken from the paper; its code not checked |
| Calibration Wizard, arXiv 1811.03264 | The next pose is the one that lowers the uncertainty of the intrinsics most, with the corners' own uncertainty | The same for "where next" | github.com/pengsongyou/CalibrationWizard, MIT |
| Hagemann et al., arXiv 2107.13484 | Splits the errors into chance and system ("bias ratio"); shows that the usual covariance is too small when the model is wrong; resampling gives a true one; expected error in the picture | **Our 0.05 % stated against 0.5 % seen is this case** | not checked |
| Hagemann et al., arXiv 2110.07322 | A board that is moved bends a little, and that does harm; a few parameters for each picture take it up | Fix the board, move the camera. The bow above says the same | not checked |
| TartanCalib, arXiv 2210.02511 | Finds the board again with a first model, for very wide lenses | Little: our lens is long | open source, own licence text |

- **KI-15 (a corner is asked for and its pictures refused):** a picture would count by what it takes off the expected error at the worst place. One that reaches a
  new corner then always counts, and one like it does not. The rule "different enough" goes.
- **`radial_coverage`:** expected error at the edge says the same in pixels, and also says when far enough is enough. Keep the measured reach beside it: the error
  is only as good as the model.
- **Stated uncertainty:** from resampled pictures. That is some 50 more fits.
- **KI-18 (half a pixel):** no paper needed. Two boards, one camera, cx and cy compared: the two-board recording above gives that as well.
- **A bent board** as three more unknowns for the whole board would show itself in the numbers. Worth trying on the two-board recordings.

## Literature on camera + IMU

Read in the text unless marked.

| Source | What it does | For us | Code, licence |
|---|---|---|---|
| Kalibr, camera-IMU wiki | Whole-recording fit with a spline; fixed target, moving rig; "excite all IMU axes", short shutter times, 20 Hz pictures and 200 Hz IMU gave good results | Same kind as our joint fit. Our IMU has 100 Hz | BSD |
| Basalt, calibration guide | Spline, fit on corners with a Huber loss, time offset only once converged | The same; can be a second opinion | BSD 3-Clause |
| Yang et al., arXiv 2201.09170 | Which motions leave camera-IMU parameters undetermined: no turning (lever arm); turning about one axis (lever arm along it); constant local turning and speed (time offset) | Backs turning about two axes and changing speed | not checked |
| Yang et al., arXiv 2308.05303 | The same for several IMUs; compares with Kalibr | Little | open source, licence not checked |
| Choi, Xu, Leutenegger, arXiv 2309.14514 | Guides a novice to the next view and the next **motion** by the information they add; stops when the best next one adds too little. Better than Kalibr in the hands of students | Closest to what the page wants to be | github.com/chutsu/yac, MIT |
| Schneider et al., arXiv 1901.07242 | Picks stretches by the covariance of the calibration itself (A, D, E criterion), divided by expected standard deviations; a still stretch adds nothing and takes nothing away | The model for a turning measure that rest does not lower | not checked |
| Grebe, Wise, Kelly, arXiv 2109.09007 | Review; a minimum quality of what is seen must be kept, else more motion is needed for the same accuracy | Agrees with "losses decide" | not checked |
| Huai et al., arXiv 2108.07200 | Rolling shutter; exposure set to 5 ms against blur | Ours is taken as global shutter | not checked |
| Furgale et al. 2013; Fleps et al. 2011 | | **not read**: the files could not be had | |
