# The rule for idea 6: lens and board shape from all pictures

**Closed 2026-12-25, 17:47, before any judge was opened.** Idea: [ADR-0012, idea 6](../adr/0012-own-camera-imu-calibration.md). Nothing below this line is changed after the run; results get their own section or file.

## What is compared

| Name | What it is |
|---|---|
| **Own** (the candidate) | `research/own_calib/lens.py`, `lens(r, believe=1)`, at the commit that adds this file: all pictures, inward number taken off (AprilGrid), one focal length, middle, k1 to k3 (fisheye k1 to k4), no sideways terms, eleven board numbers |
| Flat | The same with the board as in its file. Shows what the board's shape adds beyond using all pictures |
| **Today** | The program 0.2.0~rc1 (2b8044b) from its command line, default settings: step 1 `camera_intrinsics.opencv` 1.4.1; step 2 standard, refined, and gyro attitude, each with the lens of its own step 1 |

In step 2 "own" is: that lens **held**, the board's shape from step 2's own pictures, tilt and delay. The focal length found by the accelerometer is shown and does not count; it belongs to trial 1.

## What was known when the limits were set

- Development data: camera 0 of EuRoC (all three recordings), of TUM-VI `imu1`, `imu3` and `cam1` (1024 px), and all rig recordings. EuRoC camera 0, two boards: today's focal lengths 0.94 % apart, own 0.13 %.
- **The second reference (Basalt's published file) was fetched after EuRoC camera 0 had missed the first one.** It agrees with "own" there. That is no success of "own".
- TUM-VI `imu2` and `imu4`, camera 0, were used in the earlier comparison of today's methods. With parts of this study no place, focal length, delay or lens was calculated on them.
- **The public boards are no control for "a flat, true board":** their shapes differ from the file (0.3 to 0.75 mm). This replaces the control first asked for. Its place take A and B2.
- The TUM-VI lens has no sideways terms in either method. Only EuRoC camera 1 tests leaving them out.
- Assumed: the TUM-VI lenses did not change between its recordings.

## A. A board that is flat: nothing may be invented (simulation)

`flat.py`: real views, real corner errors, a flat board. Development views, done: shape invented at most 0.08 mm, focal length off by at most 0.046 % (flat: 0.038 %). To be repeated on the views of TUM-VI `cam7` (the shortest) and EuRoC `cam_april`, camera 1, five seeds.

- **Yes:** shape invented at most 0.12 mm, and focal length off by at most 0.08 %. **No:** more than 0.2 mm or 0.15 %. Between: open.

## B. Step 1 repeats better (the main question; needs no reference)

**B1. TUM-VI `cam2` to `cam8`, 512 px, both cameras: 14 lenses.** Scatter: standard deviation over the seven recordings, both cameras pooled. Focal length and middle (both directions pooled) judged separately.

- **Better:** at most 0.7 times today's. **Miss:** more than 1.1 times today's. Between: no difference shown.
- The board's shape is worth having if "own" is at most 0.8 times "flat" in one of the two and at most 1.1 times in the other.

**B2. The same board seen by two lenses.** In each of the seven recordings the shape found by camera 0 against camera 1, root mean square over the corners; the middle of the seven.

- **Real:** at most 0.15 mm, and at most half the shape itself. **Invented:** 0.25 mm or more, or as large as the shape. Between: open.

**B3. EuRoC camera 1, two different boards** (`cam_april`, `cam_checkerboard`).

- **Better:** focal lengths within 0.25 % and middles within 2 px, both closer together than today's. **Miss:** either is farther apart than today's. Between: open.

## C. Step 2 is not harmed

**C1. TUM-VI, six recordings:** `imu2`, `imu4` camera 0, `imu1` to `imu4` camera 1, 1024 px. Lens from `cam1`, 1024 px, same camera. Mean distance from the place, against **both** published references, compared with the best of today's three ways.

- **Not harmed:** at most 0.5 mm more than today's best, against both. **Harmed:** more than 1.0 mm, against either. Between: open.
- **A win cannot be shown here:** the references are 1.8 mm apart, and today's methods are within about 3 mm.

**C2. EuRoC `imu_april`, camera 1** (pictures taken from its bag), with the lens of each of the two boards: how far apart are the two places?

- **Better:** closer than with each of today's three ways. **Miss:** farther than with two of them. Between: open. The distance from the references is shown and decides nothing: they are 8 mm apart.

## D. The ruler, on the rig's AprilGrid

Own prediction from the pictures, sent before anyone measured: the bottom side (tags 0 to 5) 1.6 to 1.7 mm longer than the top (30 to 35), left and right equal within 0.2 to 0.3 mm.

- **Bottom wider by 0.8 mm or more: yes, the board explains it. By 0.3 mm or less, or the top is wider: no, my explanation is wrong. In between: open.**
- Calculated with it: if the lens itself had the sideways terms, the pictures would show a shape of only 0.1 mm, not 0.4 (*simulated*).

## E. The rig's next step 1 recording (the fair judge)

Lens not touched, at least 1000 pictures with the board. "Own" is run as it is.

- **Middle, predicted 937, 613.5 px.** Yes: within 5 px each way. No: more than 10 px either way. Between: open.
- **Focal length, predicted 2393 px.** Yes: within 0.5 %. No: more than 1 %. Between: open. *The checkerboard of 12-24 gave 2376.5, 0.7 % off. So this is not settled, and the shape is not claimed to explain it.*

## The verdict

- **Holds on public data:** A yes; no "miss", "invented", "harmed" anywhere; and "better" in at least one of B1 focal length, B1 middle, B3.
- **Fails:** A no, or "miss" for either part of B1, or "invented", or "harmed".
- **Anything else: open.** For the rig, D and E decide, not the public data. Until then its results are "consistent", not "right".
- A recording that cannot be run is named and not replaced.
