# The rig's recordings of 2026-12-24: why step 2 failed, and what they say about the focal length

Research. Nothing here adopts a calibration, changes a check or makes a recording count. Evidence is labelled by type.

## In short (2026-12-25, 13:15)

**There is still no camera + IMU calibration to use.** The best set of numbers so far, from three recordings (12-23 174713, 12-24 203607 and 204223), none of which passed its checks:

| | Best estimate | Not known better than |
|---|---|---|
| Camera from the IMU, forwards (IMU x) | +82 mm | 16 mm |
| to the right (y) | +48 mm | 8 mm |
| down (z) | -28 mm, so 28 mm up | 8 mm |
| Rotation from exactly parallel axes | 1.0, -0.1, 0.3 deg | 0.2, 0.3, 0.3 deg |
| Time shift | -21.6 ms | 0.3 ms |

- **Why step 2 failed twice:** the board was cut off by the picture's edge in about half of the pictures, and a picture that shows only a small part of it gives a wrong attitude. By the rule written beforehand this is **named as the cause of the failed
  scale**. For the correlation it is most likely the cause too: with the pictures of the whole board alone it reads 1.000 and 0.999, but the second half of the rule was not met. The gravity of 204223 is not the board, it is today's method.
- **What to do differently:** [the recipe for step 2](step2_recipe.md), kept in that one place. In short: the guide's own numbers, which were not followed. The view was swung 13 to 18 deg past the board's middle, twice what the guide asks, from about 1.9 m instead of 2.5; from 1.83 m there is room for 6.
- **What limits the numbers is the camera's focal length,** 2378 to 2424 px in three calibrations: 0.8 mm forwards for each pixel. The accelerometer (about 2383) and the checkerboard pictures that the program did not use (2380 to 2387) both lean towards
  the upper half, about +90 mm forwards. That is a lean, not a result; the table stays as it was given.

### What stays unknown without a new recording

| Question | Why these recordings cannot answer it | What would |
|---|---|---|
| The focal length, to better than about 20 px | Three calibrations differ by 46 px. Parts of last evening's checkerboard recording differ by 88 px, so it does not decide between them | Step 1 again, sharp and not overexposed, many slanted views, near and far; best with both boards on the same day |
| Is the checkerboard bent? | The test on shape met one of its three conditions | A ruler held along its edges and diagonals, and a photograph of the gap |
| Is overexposure why the corners lie inside the tags? | Light, distance, blur and board changed together | Two still recordings of the same scene, one overexposed, one not |
| Does a good step 2 pass every check? | Neither recording is good | The next step 2, made as above |
| Is the time shift the same every day? | 170834 was timed by arrival, so only two days can be compared (within 0.33 ms) | Comes with every further recording |
| Why the crossings of the tag lines are found on only 65 % | Not looked into further, since the rule asked for 80 % | Sharper pictures may settle it by themselves |

## Written before the step 2 recordings were seen

Known so far, from the rig's session (real hardware, program 0.2.0~rc1 on the rig, not run by me): step 1 with the checkerboard passed (fx 2409.97, stated focal error 0.09 %) and is in use. Step 2 with the AprilGrid failed twice: 203607 and 204223, correlation 0.804 and 0.838 (0.9 asked), scale distance 0.085 and 0.074 (0.03), gravity 0.212 and 0.172 m/s2 (0.1), halves 0.39 deg / 1.8 ms / 17 mm and 1.07 deg / 7.1 ms / 127 mm. By the [choice rule](camera_imu_choice_rule.md) neither counts for the choice of the method (correlation under 0.9). Their lever arms (50.8 and 59.5 mm) were told to me before step `count` was run.

### A. Why did step 2 fail? What counts as a cause

Asked for each failed number by itself: correlation, gravity, scale and halves may have different causes. A cause is named only when **both** hold, otherwise it is called possible:
1. **Taken away:** without it, the number of tonight's recording moves at least half of the way to its limit (or over it), **and** further than when as many pictures are left out at random (five draws, all of them).
2. **Put in:** the same thing put into a recording that did not have it moves that number the wrong way by at least half as much. For the correlation that is 170834 (0.97). For scale and gravity no rig recording is good enough: a public recording whose checks pass is taken (EuRoC's `imu_april`), and if it does not fit, the cause stays "possible".

Tried: the missing pictures (the same pattern of losses), small pieces of the board (whole boards only), blur (pictures left out by the smear the gyro predicts), too little turning, the times (stamps of both streams, the shift in stretches of 30 s), the camera calibration in use, and the method. For the method: on 12-23 today's method read the scale as 0.34 and 0.60 where the gyro attitude method read 0.97 and 0.995 from the same pictures. So the first question is whether tonight's scale failure is today's method again. The scale is read with its sign, not as a distance from 1.

**Amended at 00:39, before any corner of tonight's step 2 recordings was found** (a review showed two holes): 170834 is not a recording without the fault, because its own pieces of the board already spoil it (00:33, 1.000 with whole boards only). So "put in" for seeing the board only in part is done like this: which tags each picture of tonight's recording shows, in the order of time and begun at three places, is put on the pictures of 170834 that show the whole board (1.000, 0.985 and 9.77 as they are, turning 0.19), the other corners are left out and the poses solved again. That base passes all three checks, so it serves for the correlation, the gravity and the scale. The same is done to EuRoC's `imu_april`, whose corners are better: it says whether pieces alone do it or only pieces together with this rig's corner errors. The cause is named only if the middle of the three beginnings on the rig's base moves the number the wrong way by at least half as much as leaving the pieces out moved tonight's.

### B. Focal length

Three are on record: 2377.6 (AprilGrid, 12-23), 2423.7 (checkerboard, 12-11), 2410.0 (checkerboard, 12-24). A calibration made from a board's pictures fits those pictures best by itself, so that alone says nothing. What says something:
1. **The AprilGrid pictures of step 2** (not used for any of the three), poses free, camera values held: the error with each, and the focal length they prefer. Once with the program's corners, once with the crossings, because the program's corners lie 0.45 to 0.48 px inwards (KI-22). Then solved freely from the still ones among them. The same evening as the checkerboard's 2410, so a change of the lens between days drops out.
2. **The checkerboard pictures of tonight** that the program did not use, the same way.
3. **The accelerometer** (gyro attitude method). It is not a witness of its own kind: it takes the board's size from the file and the accelerometer's scale as perfect. The ruler gave 494 x 495 mm against the file's 496, which is 0.2 to 0.4 %, as much as lies between 2410 and 2424. So it is run with the file's size, with the ruler's size, and with focal length and size both unknown; the range of the three is its error.

Spread: 10 s blocks drawn again. The three calibrations differ by up to 30 px in the middle of the picture, so the preferred focal length is searched from each calibration's own middle and distortion. If it moves with that, the range is said.

**What is decided:** a witness speaks for one of the three only if the range of twice its spread, over all three starts, holds one of them and not the others. If it holds two, it does not choose between those two. If none, that is said.

### C. How repeatable is tonight's checkerboard result?

Halves and thirds in time, each solved as the program does, each against **its own** stated error. The stated error holds if the parts differ by at most twice what their own stated errors allow together. Draws of other pictures over the whole recording share the same holds of the board and look too good: they are reported as what the choice of pictures does, not as proof.

### D. Time shift

Compared between recordings timed the same way only (tonight's and 174713, if tonight's have running stamps; 170834 was timed by arrival). Agreement within 5 ms is the choice rule's limit; whether it is better than 1 ms is said as well.

### E. Before anything else

The copy is complete (number of pictures = rows of data.csv = "written" in capture.json), and the rig's own numbers (0.804 and 0.838, -20.53 and -22.36 ms, 50.8 and 59.5 mm) come out again here with the settings of its records. If they do not, the reason is found first. Then step `count`, written down, then the methods.

Written at 00:07 and made stricter at 00:09 on 2026-12-25 after a review, before any step 2 file was here. Program: `next` 2fdd601 (algorithms as in 0.2.0~rc1). Calibration in use on the rig: checkerboard of 12-24 (its distortion is read from the records). Copy verified: not yet.

## Results

### Missing pictures (dataset replay: the stamps of five recordings, `e68_stamps.py`, 00:14)

| Recording | Missing | Since when |
|---|---|---|
| 12-23 170834 (program 0.1.0) | 9.4 % | from the start |
| 12-23 174713 (0.1.0) | 0.3 % | never |
| 12-24 200117, checkerboard (0.2.0~rc1) | 0.1 % | never |
| 12-24 203607 | none, then 8.5 % | from 59.2 s, 20:37:09.5 by the clock |
| 12-24 204223 | 8.1 % | from the start |

- They do not follow the turning (0.85 against 0.91 rad/s elsewhere in the lossy part of 203607; 0.48 against 0.49 in 204223).
- After each of the 458 losses the next picture was held back: in 86 % it came 199 to 204 ms late, in 98 % 195 to 215 ms, never more than 226 ms. That is when the driver publishes the fifth picture after the lost one: ROS's reliable transport waits for a picture of which a piece was lost until the driver gives it up. So they are lost between the camera's driver and the listener, not in mscal's queue. `lost_transport` in capture.json stays 0: the middleware does not report them.
- What switches it on is open. It is not new in 0.2.0~rc1, not the trial calculation (step 1 only) and not ENOUGH at 60 s.
- Which transport (00:20, stamps only): 251 pictures came late with nothing lost before them, so they were repaired. Their delays lie at 60, 110, 160 and 210 ms, about 11 ms after each following picture is published (87 % of them 5 to 20 ms after such a step). That is Fast DDS asking with every new picture what is missing and sending it again; a camera resending over its cable would not follow the rhythm of the later pictures. A lost picture's successor is released 2 ms after the fifth later one is published: nothing has to be sent then. A GigE frame retention of 200 ms does not fit: the release comes 288 ms after the lost picture's stamp, at least 268 ms after its first packet.
- On the Jetson (read there by its session, not by me): the pictures go through Fast DDS shared memory, no UDP errors at all, nothing in the journal at 20:37:09. My first guess, a small receive buffer, was wrong.
- Guess, not proven: the shared segment is smaller than a picture (2.3 MB); a listener that is late once loses pieces, and sending them again keeps it late. Fast DDS's documentation gives 512*1024 bytes as the default size and warns of data loss when it is close to or smaller than the data (looked up by the managing session, not by me; the size on the Jetson is not read yet). The reproduction without the camera and a warning on the page are KI-54, with another session.

### Missing pictures put into other recordings (dataset replay, `e72_why.py losses`, 00:32)

204223's rhythm of losses (8.1 %), begun at three places, put into 174713, 170834 and EuRoC's `imu_april`: the correlation moves by at most 0.014, the gravity not at all, the scale by at most 0.02, the lever arm by at most 6 mm. **So the missing pictures are not why step 2 failed.**

## A sturdier correlation check for boards seen in part: the rule, written at 00:34 before any corner of tonight's recordings was found

What is known: on 12-23's 170834 today's method with only the pictures that show the whole board reads correlation 1.000, scale 0.985 and gravity 9.77 instead of 0.968, 0.333 and 9.74 (`e72_why.py away`, 00:33). The measure M2 of [KI-42's tests](camera_imu_correlation_measure.md) weighs every pair of pictures by how well its corners fix the board, without looking at the gyro. It let nothing pass there that today's check fails, and was dropped only because it does not help against one wrong pose of a whole board. It was read on the rig's five older recordings (0.94 to 0.99).

Tonight's two recordings are new data for it. **M2 with the limit 0.90 is worth proposing if, on both:**
1. the recording as it is reads at least 0.90;
2. it falls under 0.90 when the same recording is spoilt: another recording's gyro; the gyro beside by 0.3, 1 and 3 s; a clock jump of 0.2 s in the middle; 10 % wrong poses. A jump of 0.1 s is reported, without a condition (today's check misses some of those too);
3. and, for the first condition to mean anything, the gyro attitude method's halves on that recording agree within its limits (1 deg, 20 mm, 5 ms). If they do not, the recording may be bad and M2 passing it speaks against M2.

M1 at 0.91 is read as information, as registered on 12-23.

## 203607, the first step 2 recording

### Does it count? (`new_recording.py count`, real data replayed on the PC, written down at 00:45 before any method's result was looked at)

Copy complete: 2479 rows, files and "written"; every picture ends properly. Turning 0.238 rad/s (0.2 asked, passed), **correlation 0.797 (0.9 asked, failed)**, IMU support 1.0 (passed), both streams timed by the ROS stamps, steady. Board found in 1822 of 2479 pictures. **It does not count.** Everything below is analysis of a recording that failed.

### Are they the rig's own numbers? (dataset replay against the record of the real run)

| | On the rig | On the PC, same settings |
|---|---|---|
| Poses, corners found | 1823, 200 900 | 1822, 200 708 |
| Correlation, gravity, scale | 0.804, 9.598, 0.915 | 0.796, 9.570, 0.908 |
| Shift, length of the arm | -20.5 ms, 50.8 mm | -23.6 ms, 49.7 mm |

The verdict is the same, the shift is 3 ms off. Settings, calibration and stamps are equal; the two machines find slightly different corners. How much that may do was tried: solving the same corners' poses from another start changes 5 of 1822 poses, and with them the correlation goes from 0.796 to 0.852 and the shift by 0.7 ms; corners shaken by 0.1 px give shifts from -21.4 to -23.2 ms. So today's numbers hang on a handful of wrong poses in this recording. That explains differences of this kind; that it is all of the 3 ms is **not shown** (the Jetson was not used).

### Why it failed (dataset replay, today's method; `e72_why.py`, `e73_lost_board.py`, `e76_flips.py`)

**The board was too often only partly in the picture.** Of the pictures with a board, 48 % show all of it; 30 % show under two thirds of it. In fast turning (over 0.52 rad/s) the board was lost in 480 of 1145 pictures: in 251 it was surely out of the picture at least in part, in 61 surely inside, the rest is undecided ([how that was told](turning_words.md)). *(Taken back on 12-25, 14:28: "of the 657 pictures without a usable board, 656 had it cut by the picture's edge just before or after". It counted a neighbouring picture with any corner missing or near the edge as proof, which nearly every fast picture has. The table below does not depend on it.)*

| Pictures used | Correlation (0.9) | Gravity (9.71 to 9.91) | Scale (0.97 to 1.03) |
|---|---|---|---|
| all | 0.796 | 9.57 | 0.908 |
| only those with the whole board (866) | 1.000 | 9.72 | 0.989 |
| as many at random (five draws) | no better than 0.83 | 9.60 to 9.68 | 0.93 to 0.96 |
| without fast turning (over 1 rad/s) | 0.553 | 9.43 | 0.880 |

By rule A:
- **Scale: named.** Leaving the pieces out goes 1.3 times the way to the limit (random draws at most 0.6). The view of these pictures put on 170834's whole boards moves the scale from 0.985 to 0.39.
- **Correlation and gravity: possible, not named.** Leaving the pieces out brings both inside their limits, better than every random draw. But put into 170834 the same view moves the correlation only from 1.000 to 0.950 (0.10 was needed) and the gravity by 0.02 (0.075 was needed).
- The same view put on EuRoC changes nothing (correlation 0.994 to 0.988, scale 0.980 to 0.980). So pieces alone do no harm; pieces **with this rig's corners** do.
- Not the cause: missing pictures (above), fast turning (without it everything is worse), the calibration in use (the same with all three).

**What is wrong with the pieces:** the pose's attitude is off by over 1 deg in 89 % of the pictures with under 32 corners, 39 % of those with 48 to 95, and in none of the 1265 with 96 and more. It is not the flat board's second solution (0 of 314). The corners are found about 0.74 px towards the inside of each tag; on one or two rows of tags that looks like a tilt. Moved outwards by that one number, measured on whole boards without the IMU, the correlation goes from 0.796 to 0.889 and the scale from 0.908 to 0.962 (174713: 0.871 to 0.960 and 0.602 to 0.906). That is the known KI-22, not a new fault.

**Crossings** (the corner search proposed on 12-23): only 64 % of the corners of this recording can be fitted, the rule asks for 80 %. By the rule they are **not used here**. On 12-23's recordings nearly all could. Why tonight's pictures are worse is open.

### The two methods (dataset replay, `e69_methods.py`, 00:47)

| Calibration | Method | Shift | Camera seen from the IMU (mm) | Halves | Failed checks |
|---|---|---|---|---|---|
| 2410 (in use) | today | -23.6 ms | 7, 49, 0 | 0.44 deg, 21 mm, 4.9 ms | correlation, gravity, scale, halves |
| 2410 (in use) | gyro attitude | -21.41 ms | 70, 41, -22 | 0.26 deg, 7 mm, 0.3 ms | correlation |
| 2378 | gyro attitude | -21.41 ms | 95, 49, -31 | 0.24 deg, 8 mm, 0.3 ms | correlation |
| 2424 | gyro attitude | -21.41 ms | 59, 51, -13 | 0.24 deg, 7 mm, 0.3 ms | correlation |

- The correlation is computed before either method and is the same for both, so **neither result counts**.
- Gyro attitude repeats 12-23's 174713: shift -21.41 against -21.57 ms, and with the same calibration the place within 3 mm (2378: 95, 49, -31 against 97, 48, -33; 2424: 59, 51, -13 against 60, 51, -11).
- The place then hangs on the focal length: about 0.8 mm along the view for each pixel. That is the largest open amount, 36 mm between 2378 and 2424.

### Focal length (B)

- **By the accelerometer:** 2378 +- 7 with the file's board, 2385 +- 7 with the ruler's, 2375 +- 10 with the size unknown, the same from all three calibrations. By the rule (twice the spread, all starts) that holds 2378 and neither 2410 nor 2424, except that the widest range (2375 +- 20) ends at 2395. **It speaks for 2378.** 174713 said 2382 to 2387 +- 4.
- **By the AprilGrid pictures, poses free:** 2424 to 2468 as they are; 2387 +- 12, 2427 +- 14 and 2426 +- 15 with the inward shift as an unknown (0.80 px). The range holds all three, so **it does not choose**. The board was seen almost from the front (tilt 5 deg in the middle), which cannot tell distance from focal length.

### What a next recording must do differently (reconstruction from the poses, `e75_distance.py`)

The board stood 1.83 m away and is 700 px high in a picture of 1200. That leaves 250 px above and below, which is 6 deg of tilting; sideways 14 deg. It went over the top in 25 % and over the bottom in 18 % of the pictures. The same movement 40 cm further back would show the whole board in 68 % instead of 50 %, 80 cm further back in 79 %. **Distance alone is not enough: the camera has to stay pointed at the middle of the board while the rig turns**, by moving around the board instead of turning on the spot. That also shows the board at a slant, which the focal length needs. *(Taken back at 13:33: a smaller circle on the spot does it, see the end of this file.)*

## 204223, the second step 2 recording

### Does it count? (`new_recording.py count`, real data replayed on the PC, written down at 06:46 before any method's result was looked at)

Copy complete: 2834 rows, files and "written"; every picture ends properly. Turning 0.249 rad/s (passed), **correlation 0.834 (0.9 asked, failed)**, IMU support 1.0 (passed), both streams timed by the ROS stamps, steady. Board found in 2466 of 2834 pictures. **It does not count.**

## One solve over three recordings: the rule, written at 06:51 before it was run on any rig recording

`joint_tool.cpp` and `joint.py` (research): 174713, 203607 and 204223 together (all timed by ROS stamps, the same flat-pressed board; 170834 stays out, its times are arrivals). Every third picture, also those with pieces. Per picture the pose and speed, per recording the shift, the biases and gravity, tied by the IMU's pre-integration. **Shared:** rotation, place and all eight values of the camera. Per recording one inward shift of the corners.

**Known already:** the solver was tried on EuRoC only. With the values held it gives the reference to 6 mm and 0.12 deg. With all free, the board's bend as an unknown pulls the focal length 1.2 % off; with a flat board 460.4 px against 458.0 (0.5 %), but the picture's middle is 6 px off and with it the rotation 0.63 deg and the place 13 mm. So the middle is the weak point.

1. **Primary variant, one only:** board flat, its size as in the file, everything else free. Others (bend free, size free, whole boards only, middle held) are shown as what the choice does, and none of them may replace the primary one afterwards.
2. **Control by simulation first:** the movements of 203607 and 204223, a camera whose values are known, 0.3 px noise, corners 0.7 px inwards. From the three calibrations as starts all must end together (focal 0.1 %, middle 1 px, place 1 mm), and at the truth within focal 0.3 %, middle 5 px, place 5 mm along each axis, rotation 0.15 deg. What misses that is not reported as found. The same with a board bent by 1.5 mm that the solve does not know: the error is reported and goes into the uncertainty.
3. **Is one camera for both days allowed?** Only if each recording alone gives a focal length within 0.5 % and a middle within 8 px of the others. If not, each day by itself, and said so.
4. **The result is usable as a set** if each recording left out in turn moves the place by at most 10 mm along each axis, the rotation by at most 0.2 deg and the shift by at most 0.5 ms.
5. **Uncertainty:** the largest of: the recordings left out in turn, the simulated error with the bent board, and the difference to the shown variants. Not the solver's own number.
6. CAD and tape are only shown. They choose nothing. None of these recordings counts by the choice rule, and nothing here is a calibration to adopt.

### Control: passed (simulation, 07:12)

The first try missed (focal 0.31 % low, place 6 mm, shift 0.3 ms). Cause: the pre-integration taken over from `vi_refine.cpp` turns the mean acceleration of an interval by the attitude at the interval's **start**, which is half a sample (5 ms at 100 Hz) too early. With the attitude in the middle: from all three starts focal +0.00 %, middle [-0.5, 0.5] px, place within 0.5 mm, rotation 0.04 deg, shift 0.01 ms. With a board bent by 1.5 mm that the solve does not know: 0.06 %, 2.4 px, 0.9 mm, 0.14 deg at most. **The same line is in the program's own refinement (`refine=ceres`)**; today's method (`lever_arm.cpp`) has the middle attitude.

### Result: the primary variant misses step 3 (dataset replay, 07:14)

| Alone | Focal length | Middle | Camera from the IMU (mm) | Shift |
|---|---|---|---|---|
| 174713 | 2407 | 938, 572 | 76, 47, -36 | -21.83 ms |
| 203607 | 2374 | 937, 591 | 98, 48, -26 | -21.75 ms |
| 204223 | 2395 | 943, 576 | 83, 53, -36 | -22.14 ms |

Each ends at the same values from every start, but the focal lengths differ by 1.4 % (0.5 % allowed) and the middles by 19 px (8 allowed), tonight's two among themselves too. **So the three may not share a camera in this solve, and its numbers are not used.** The scatter is far larger than in the simulation: something real is not in the model. Not the stamps: both streams run evenly to 0.01 ms.

## Second variant (J2): the rule, written at 07:15 before it was built

Reason, from the physics and not from the rig's results: the solve takes one accelerometer bias for the whole recording and weighs the accelerometer to about 0.001 m/s2. A scale or axis error of 0.1 % changes the reading by 0.01 m/s2 whenever the rig tilts. So the biases may wander: one per 5 s, tied to the one before by 0.01 m/s2 (accelerometer) and 0.0005 rad/s (gyro). These numbers are set now and not tuned. Everything else as in the primary variant.

Same conditions: the simulated control again; step 3 (focal 0.5 %, middle 8 px between the recordings alone); then steps 4 to 6. If it misses step 3 as well, no joint solve is used for tonight's answer.

### Result of J2: misses step 3 as well (dataset replay, 07:19)

Its simulated control passes (focal +0.02 %, middle [-0.6, 1.1] px, place 1 mm). Alone the recordings give 2399, 2370 and 2393 px, middle 576, 592 and 576: 1.2 % and 17 px apart. **By the rule no joint solve is used for tonight's answer.** What the model still lacks is not known. EuRoC says the same: with all values free its focal length is 461 instead of 458 and its middle 6 px off, with the wandering biases as without them.

## 204223: results (dataset replay, 06:48, same scripts and rules as for 203607)

**The same numbers as on the rig:** correlation 0.834 (rig 0.838), shift -21.95 ms (-22.36), arm 59 mm (59.5), 2466 poses (2468).

**Why it failed:** the same as 203607, less strongly. Board whole in 56 % of the pictures that show one; poses off by over 1 deg in 75 % of the pictures with under 32 corners and in 0 of 1386 with the whole board.

| Pictures used | Correlation | Gravity | Scale |
|---|---|---|---|
| all | 0.834 | 9.64 | 0.913 |
| only the whole board (1386) | 0.999 | 9.66 | 1.009 |
| at random, the best of five draws | 0.906 | 9.66 | 0.981 |
| corners moved outwards by 0.65 px | 0.924 | 9.66 | 0.975 |

By rule A: scale **named** again (the view put on 170834: 0.985 to 0.84); correlation possible (put in it moves 0.02, 0.08 was needed). **Gravity: not the pieces** (leaving them out goes 0.2 of the way, random draws reach 0.4). The gyro attitude method reads 9.767 from the same pictures, inside the limit, so here the gravity is today's method.

82 of the 368 pictures without a board are one run at the start of the recording, before the board came into view.

**Methods:** gyro attitude -21.74 ms, camera from the IMU 66, 47, -25 mm with 2410; 93, 54, -34 with 2378; 54, 58, -16 with 2424; halves 0.37 deg, 8 mm, 0.1 ms. Failed: correlation only. Today's method fails six of the checks.

**Focal length:** by the accelerometer 2383 +- 5 (file), 2385 +- 5 (ruler), 2386 +- 6 (size unknown), from all three calibrations: it speaks for 2378 again. By the pictures with the inward shift unknown 2372 +- 8, 2398 +- 9, 2399 +- 10: does not choose.

**Crossings:** 65 % fitted, under the 80 % of the rule, so not used here either.

## The sturdier correlation check M2: the rule of 00:34 is met (dataset replay, 06:49)

| | 203607 | 204223 |
|---|---|---|
| as it is (at least 0.90) | 0.921 | 0.956 |
| the other recording's gyro | 0.02 | -0.10 |
| gyro beside by 0.3 / 1 / 3 s | 0.54 / 0.48 / 0.25 | 0.45 / 0.36 / 0.20 |
| clock jump of 0.2 s | 0.70 | 0.69 |
| 10 % wrong poses | 0.08 | 0.03 |
| clock jump of 0.1 s (reported only) | 0.896 | **0.908, not noticed** |
| halves of the gyro attitude method | 0.26 deg, 7 mm, 0.3 ms | 0.37 deg, 8 mm, 0.1 ms |

So M2 at 0.90 is **worth proposing**. It is not built, no check is changed, and the two recordings still do not count: a proposal cannot pass the recordings it was judged on.

## Is the accelerometer a good witness for the focal length? (dataset replay against published values, 06:50)

The same script on public recordings: EuRoC 459 +- 3 (published 458.0); four of TUM-VI 379 to 380 +- 1 (published 380.8). It is right to 0.4 % or better there. On the rig that would be 10 px, and 2410 lies 27 px from 2383.

## Between recordings and between calibrations (gyro attitude, 174713, 203607 and 204223; 07:31)

| Calibration | Place, mean of the recordings (mm) | Range between recordings | Rotation from exactly parallel axes (about the IMU's x, y, z, deg) |
|---|---|---|---|
| 2378 (AprilGrid, 12-23) | 95, 51, -33 | 4, 6, 3 | 1.00, -0.23, 0.17 |
| 2410 (checkerboard, 12-24; two recordings) | 68, 44, -24 | 4, 6, 3 | 0.98, 0.00, 0.51 |
| 2424 (checkerboard, 12-11) | 58, 53, -15 | 6, 7, 3 | 0.93, 0.15, 0.05 |

Shift: -21.57, -21.41 and -21.74 ms whatever the calibration: the three agree within 0.33 ms (D: within 5 ms, and within 1 ms). 170834 stays out, it was timed by arrival.

## The checkerboard recording 200117 (C and B2; real pictures, solved on the PC, 07:58)

The program's own result comes out again: 2410.0 from the same 36 views. **Its stated +- 2.2 px does not hold:**

| Views | Focal length fx | Own error | Middle |
|---|---|---|---|
| the program's, first / second half | 2395 / 2384 | 7 / 5 | 892, 588 / 953, 639 |
| the program's, thirds | 2367 / 2385 / 2385 | 12 / 13 / 5 | 884, 581 / 949, 641 / 952, 638 |
| 36 still ones, halves | 2411 / 2403 | 6 / 3 | 879, 585 / 921, 599 |
| 36 still ones, thirds | 2405 / 2366 / 2404 | 6 / 7 / 3 | 873, 583 / 910, 598 / 924, 611 |
| the nearer / the farther half | 2402 / **2454** | 3 / 9 | 921, 603 / 866, 558 |
| 100 random draws of 36 | 2412, spread 11, from 2361 to 2449 | | |

The thirds of the still ones lie 5 times further apart than their own errors allow (2 asked): **does not hold**. Near and far disagree by 52 px, which a flat board and one lens cannot do.
With every corner of the board free (OpenCV): fx 2372, fy 2370 instead of 2404 and 2411, and the board 3.0 mm from a plane.

**The 3379 pictures that the program did not use** (B2, `e70_prefer.py`, 13:07; poses free, middle and distortion held; spread from 10 s blocks):

| Started from | Focal length they want | Halves of the recording |
|---|---|---|
| 2377.6 | 2380 +- 16 | 2359, 2384 |
| 2410.0 | 2387 +- 14 | 2374, 2389 |
| 2423.7 | 2386 +- 11 | 2375, 2388 |

By the rule of B they do not choose between 2378 and 2410, and they speak against 2424. **They do not ask for 2410, the value made from 36 pictures of the same recording:** their middle is 2380 to 2387, where the accelerometer lies as well (2383). Half of them see the board tilted by less than 10 deg, which is why the spread is wide.

### Is the checkerboard's shape the reason for 2410? The rule, written at 08:00, before the parts are solved with a shape

Known: the one solve above, and that on EuRoC a free bend pulled the focal length 1.2 % the wrong way. So one solve with a shape proves nothing. The shape here is the simple one of `joint_tool`: two heights, one along each side of the board, growing with the square of the distance from the middle. The parts are the four pairs above (halves and thirds of the still ones, near and far) and the program's halves.
**The shape is named as the reason only if all three hold:**
1. the focal lengths of the parts lie at most half as far apart with the shape as without (largest difference over halves, thirds, near and far of the still ones);
2. every part of 36 views finds the same shape: each of the two heights within 1.5 mm of its middle value, and not zero (the middle at least 1 mm for one of them);
3. all still views together then give a focal length inside 2383 +- 10, the accelerometer's.

**Result (08:00): by the rule the shape is not named, it stays possible.** Of the three conditions only the last holds.

| Views | Flat board: fx | Bent board: fx (own error) | Heights at the two sides (mm) |
|---|---|---|---|
| halves | 2411 / 2395 | 2418 (4) / 2366 (1) | -0.7, +0.7 / -1.5, +0.6 |
| thirds | 2405 / 2366 / 2397 | 2408 (4) / 2382 (5) / 2370 (1) | -0.7, +0.5 / -0.8, +0.9 / -1.4, +0.6 |
| near / far | 2394 / 2449 | 2366 (1) / 2436 (7) | -1.5, +0.7 / -0.6, +0.6 |
| 140 still ones together | 2399 | **2371** (1) | -1.4, +0.6 |
| the program's 36 | 2410 | 2384 (2) | -1.1, +0.6 |

1. Parts apart by 82 px flat, 70 px bent (at most half asked): missed. 2. Heights within 0.7 mm of their middle, but the middle is 0.82 mm (1 asked): missed. 3. All together 2374, mean of fx and fy (2373 to 2393 asked): met.
What can be said: the checkerboard recording does not fix the focal length to better than about +- 20 px, whatever is said about its shape. So 2410 does not contradict the accelerometer's 2383.

## The small squares searched as "not separated": the rule, written at 08:01 before any corner was searched that way

Asked for by the managing session after a measurement of gui-polish (not mine): in 174713, 203607 and 204223 `separate_corners = 0` finds more tags in pictures that show the whole board, and the corners lie less far inside. The setting on the rig was 1 (decided by the program). Same pictures, same calibration for each recording as before (2378 for 174713, 2410 for tonight's), only this value stated as 0.

- **"Better" is said only if in all three:** more pictures have 96 corners or more, fewer poses are off by over 1 deg (the gyro is the judge), and the correlation is higher. If one of the nine fails, it is said which.
- **Do the checks pass?** Reported for both methods. A recording that passes this way **still does not count**: the setting was chosen after looking. It would only say what to state in the board's file for the next one.
- **The place moves** if it moves by more than the recordings differ among themselves (4, 6, 3 mm along x, y, z). **The focal length by the accelerometer moves** if it moves by more than 10 px (what that witness is good for on public data).
- **The inward shift** is measured on whole boards as before (`e77`).

### Result: not better by the rule, 4 of 9 (dataset replay, 12:57)

| | 174713 | 203607 | 204223 |
|---|---|---|---|
| pictures with 96 corners and more | 4616 -> 5084 | 1272 -> 1332 | 1964 -> 2186 |
| poses off by over 1 deg | 7.1 -> **7.9 %** | 17.3 -> 16.8 % | 8.2 -> **8.7 %** |
| correlation | 0.871 -> **0.811** | 0.796 -> **0.727** | 0.834 -> **0.754** |
| inwards | 0.73 -> 0.81 px | 0.74 -> 0.70 px | 0.65 -> 0.70 px |
| gyro attitude: place (mm) | 97, 48, -33 -> 97, 50, -32 | 70, 41, -22 -> 70, 43, -21 | 66, 47, -25 -> 66, 49, -23 |
| gyro attitude: shift | -21.57 -> -21.60 ms | -21.41 -> -21.42 ms | -21.74 -> -21.74 ms |
| focal length by the accelerometer (file) | 2382 -> 2378 | 2378 -> 2378 | 2383 -> 2381 |
| failed checks, gyro attitude | correlation | correlation | correlation |
| failed checks, today's method | 3 -> 3 | 4 -> 5 | 6 -> 5 |

It finds more of the board in all three, as gui-polish measured. But the corners scatter more (0.90, 0.98 and 0.93 px against 0.63 to 0.81), and the correlation is lower in all three. **No recording passes this way. Neither the place nor the focal length moves.** "Separated" stays the better statement for this board. (174713's 2382 is the value of 12-23, in the summary of the methods above.) The correlation by M2 reads 0.920, 0.893 and 0.916 with these corners: 203607 would miss 0.90, so M2 depends on the corner search too.

## Overexposed white and corners inside the tags (real pictures, `e81_light.py`, 08:00 and 12:57)

| Recording | White beside the tags | Edges with white at 250 or more | Corners inwards |
|---|---|---|---|
| 12-22 153555 | 219 | 0 % | 0.26 px |
| 12-22 164403 | 239 | 11 % | 0.34 px |
| 12-22 165134 | 255 | 87 % | 0.42 px |
| 12-23 170834 | 255 | 100 % | 0.53 px |
| 12-23 174713 | 255 | 100 % | 0.73 px |
| 12-24 203607 | 255 | 100 % | 0.74 px |
| 12-24 204223 | 255 | 99 % | 0.65 px |
| EuRoC | 255 | 100 % | 0.08 px, but its edges are sharp (1.0 px wide against 2.3 to 3.0) |

*Calculated:* white that would read 300 to 400 but is cut off at 255 moves the middle of an edge blurred by 1.5 to 2 px by 0.4 to 1.2 px into the black. That is the size seen, and it explains why EuRoC with sharp edges has almost none. **A strong lead, not proof** *(at 13:31: too much said, see below)***:** light, distance, board shape and day changed together. The proof is a recording of the same scene at two exposures.

### Does it hold within one recording? The rule, written at 13:29, before a picture was looked at this way

gui-polish measured overexposure on the preview and finds: EuRoC is at the limit in 98 to 100 % of its pictures and passes, and in shares of a tag's side its corners lie about as far inwards as the rig's. So the table above, which compares days, is weak: light, distance and blur changed together.
Within one recording the board, the lens, the day and the exposure setting are the same. In 164403 and 165134 some pictures are at the limit and some are not.
- Whole boards only. White is the middle value beside the tags' edges; "at the limit" 250 and more, "not" under 240. The inward shift is that of the single picture.
- Every picture at the limit is paired with the one not at the limit whose tag side is within 3 px and whose turning speed is within 5 deg/s; the nearest one. A recording counts with 50 pairs or more.
- **Supported** if the ones at the limit lie further inwards by 0.08 px or more (half of what lies between 153555 and 165134) in every recording that counts. **Not the main reason** if by under 0.04 px in every one. Else open.

**Result (13:31, `e83_light_within.py`): open by the rule, and small where it shows.**

| Recording | Pictures at the limit / not | Pairs (with so many others) | The ones at the limit lie further inwards by |
|---|---|---|---|
| 12-22 164403 | 332 / 694 | 172 (89) | 0.12 +- 0.03 px |
| 12-22 165134 | 657 / 46 | 273 (28) | **0.05** +- 0.03 px |
| 12-23 170834 | 1105 / 19 | 699 (17) | 0.12 +- 0.03 px |
| the other five | all or none at the limit | - | cannot be asked |

Like distance, like turning, like blur (edges 2.75 to 3.5 px). All three point the same way, one is under the 0.08 asked. So overexposure goes with 0.05 to 0.12 px, of the 0.3 to 0.7 px that are there. The pairs compare a little too bright with not quite: the last three recordings, brighter still, may have more of it. **"A strong lead" was too much.**

**In one unit, measured twice** (`e83`, with lens and pose; `e84_side_pitch.py`, only a tag's side against the distance to its neighbour in the picture, no lens, no pose):

| | Tag's side | Inwards at each corner, e83 / e84 | The same in shares of the side |
|---|---|---|---|
| EuRoC | 33 px | 0.05 / 0.05 px | 0.17 / 0.15 % |
| 12-22 153555 | 81 px | 0.23 / 0.19 px | 0.27 / 0.23 % |
| 12-22 164403 | 75 px | 0.29 / 0.26 px | 0.38 / 0.34 % |
| 12-22 165134 | 83 px | 0.41 / 0.43 px | 0.56 / 0.52 % |
| 12-23 170834 | 80 px | 0.49 / 0.50 px | 0.62 / 0.63 % |
| 12-23 174713 | 80 px | 0.70 / 0.66 px | 0.83 / 0.83 % |
| 12-24 203607 | 85 px | 0.68 / 0.68 px | 0.80 / 0.80 % |
| 12-24 204223 | 85 px | 0.60 / 0.59 px | 0.69 / 0.70 % |

gui-polish measured it again, tag by tag against its two neighbours, and took its "EuRoC as much as the rig" back (13:41, its numbers): EuRoC -0.03 %, 153555 0.10, 165134 0.49, 170834 0.66, 174713 0.89, 203607 0.82, 204223 0.75 %. **Three ways now agree:** EuRoC has next to nothing, the rig up to 0.9 %, and white at the limit alone does not make the shift.

**What stays of the advice:** a shorter exposure is worth doing, since it cuts blur and takes the overexposure away. That overexposure is *the* reason for the inward corners is not shown, and it is not why step 2 failed: EuRoC is at the limit throughout and passes.

## How to move in step 2 (13:33)

*The recipe as it stands is in [step2_recipe.md](step2_recipe.md). Here is how it was found.*

**I advised to walk around the board instead of turning on the spot. That was reasoned, not tried, and it is taken back.**

**What was done** (dataset replay, `e86_aim.py`; 95 % of the pictures with 48 corners or more, so in truth it was more):

| | 174713 | 203607 | 204223 | The guide |
|---|---|---|---|---|
| Up and down past the board's middle | 13 deg | 14 deg | 13 deg | 6.5 deg |
| Left and right | 15 deg | 18 deg | 13 deg | 6.5 deg |
| Distance (middle) | 1.95 m | 1.83 m | 2.06 m | 2.5 m |
| Beside the board's normal, nine tenths within | 6 deg | 8 deg | 9 deg | - |

**The view was swung twice as wide as the guide asks, from nearer.** From 1.83 m there is room for 6 deg up and down before the board is cut.

**What the geometry says** (*calculated*, `e85_movements.py`: hand unsteady by 0.8 deg, no pictures, no noise, nothing solved):

| Movement | Whole board | Weakest turning (0.2 asked) | Camera |
|---|---|---|---|
| The guide's circle, 6.5 deg in 1.2 s, and roll with a push, at 1.83 / 2.07 / 2.3 / 2.5 m | 86 / 95 / 99 / 100 % | 0.27 rad/s | hardly moves |
| Circle of 5 deg in 1.0 s, at 2.07 / 2.3 / 2.5 m | 100 % | 0.27 rad/s | hardly moves |
| Only around the board, 30 cm to each side and up and down, once round in 2.5 s | 100 % | 0.22 rad/s | 0.76 m/s, 2.1 m/s2 |
| The same, 50 cm in 4 s | 100 % | 0.22 rad/s | 0.79 m/s, 1.5 m/s2 |
| The same, 30 cm in 5 s | 100 % | **0.11** | 0.39 m/s |
| Walking left and right only, 50 cm in 6 s or 1 m in 12 s, with the roll | 100 % | **0.04** | 0.41 m/s |
| The guide's circle while slowly walking 50 cm to each side in 20 s | 100 % | 0.27 rad/s | 0.14 m/s |

Going around the board turns the camera only as fast as it goes round. For enough turning a person would have to swing the rig half a metre up, down and sideways at 0.8 m/s for two minutes. Walking left and right turns about one axis only.

**Distance and focal length** (*derived*, and it agrees with the recordings): if the focal length is wrong by a share, every distance along the view is wrong by the same share, and all of it goes into the place of the camera. So one px of focal length moves the place by (distance / focal length): 0.81, 0.76 and 0.86 mm by calculation for the three recordings, 0.80, 0.78 and 0.85 mm seen. **From 2.3 m it is 0.97, from 2.5 m 1.05.** Moving sideways or around the board does not help against it. What can tell a wrong focal length from a wrong place is a change of the distance: the push forward and back, or a part from nearer and a part from further away.

### Should the guide's numbers change? No (*calculated*, 13:37, the same geometry)

A hand is often slower than asked. Weakest turning when circle and roll are slowed down alike (0.20 is asked), and the share of pictures with the whole board from 2.3 / 2.5 m, with a hand unsteady by 0.8 deg and by 1.6 deg:

| Once round in | 5 deg | 5.5 deg | 6.5 deg (the guide, 1.2 s) |
|---|---|---|---|
| 1.0 s | 0.27 | 0.32 | 0.32 |
| 1.2 s | 0.23 | 0.27 | 0.27 |
| 1.5 s | **0.19** | 0.22 | 0.22 |
| 1.8 s | 0.16 | **0.19** | **0.19** |
| Whole board, steady hand | 100 / 100 % | 100 / 100 % | 98 to 99 / 99 to 100 % |
| Whole board, unsteady hand | 98 to 99 / 99 % | 98 / 99 % | 94 to 95 / 97 % |

- **The guide's 6.5 deg in 1.2 s from 2.5 m is right as it stands:** it bears a hand that is a third slower; 5 deg in 1.0 s bears the same third, but only if one starts at once round per second. At the guide's own speed 5 deg gives 0.23 and hardly any room.
- **My 5 deg of 13:33 is therefore not better.** It was meant to keep the board in the picture, and from 2.5 m the guide's circle does that too. What went wrong was not the guide's number but that it was not followed: twice as wide and from 1.9 m.
- Turning longer does not help a turning that is too slow: the check looks at the strength, not at the time.
- Less than 2.3 m does not go with 6.5 deg: 95 % whole from 2.07 m, 86 % from 1.83 m, with the steady hand.
- Not in it: pictures lost by blur (the simulation of 12-22 read 0.255 with them where this reads 0.27), and whether a person can hold 6.5 deg.
