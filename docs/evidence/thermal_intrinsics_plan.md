# Plan: a rough lens for the thermal camera, from recordings without a board

Fixed 2026-12-31, 15:27, before any run. Recordings of 2026-12-24, 160548 (315 s) and 161504 (787 s), 160 × 120 pixels, 7.8 pictures a second, IMU at 200 Hz. The camera model is not known, nothing is assumed about it, and no data sheet is looked at before the numbers stand.
Seen so far: contact sheets of 48 pictures, the turning by the gyro. No focal length has been calculated.

## Ways

| | Uses | Weak points |
|---|---|---|
| A. Turning | Points above the horizon followed from picture to picture, against the gyro's turning between the two times. Solved together: focal length, first distortion value, the turning axis in the camera, time offset (one per recording) | Near points move by the driving (f too **high**); the sensor's fixed pattern stands still (f too **low**); time offset; smear |
| B. Paving | The paving lines meet in a point at infinity. How it moves across the picture with the heading gives f. It does not feel the driving | Finding thin lines; distortion bends them; heading drift |
| C. Two line families | The paving's two families stand at a right angle: both points at infinity in one picture give f without the IMU | Both families must be 25 to 65° off the viewing direction, else **open**; the right angle is checked against the heading |

What they share: A and B the gyro and the lens assumptions; B and C the line finding. **None is fully independent of the others.** Not shared by A and B: the driving, the fixed pattern, the line finding.

## Against the known faults

- **Fixed pattern:** estimated from the turning pictures of each stretch between two gaps of the camera, and taken off. Nothing is followed across a gap.
- **Driving:** ~~only turns with a speed under 0.15 m/s by `/nav/odometry`~~. **Changed 15:27, before any run:** no turn is that slow (15 pictures), all were driven at about 1 m/s. Instead speed and direction come from `/nav/odometry`, and each point's distance is unknown:
  only the part of its motion that no distance explains counts fully (one over the distance: 0.03 ± 0.03 per m). The camera's place ahead of the IMU is not known: ±0.5 m goes into the lens share.
- **Gyro bias:** from the still stretch next to each turn.
- f is shown against contrast, turn rate, picture row and speed. **A trend is a bias, not scatter.**
- A long still stretch counts as one observation, however many pictures it has.

## Error of a way

Root of the sum of squares of: the scatter over blocks (separate turns); half the difference between the two recordings; and the **lens share**: how far f moves with the middle ±8 px in each direction, and, where a way does not solve for it, with the first distortion value over the range the other way leaves open (−0.5 to 0 if none does).

## What counts

- **f:** pixels, square pixels, in the middle of the picture; the horizontal field of view beside it.
- **Agreement:** A with B, or A with C, differ by at most 5 % **and** by at most 2 of their errors together, each error at most 5 %. Then f is given with the largest of the difference and both errors.
- **Otherwise "not known",** with both numbers.
- **Made-up test first:** same movement, known f, with fixed pattern, points at finite distance and a lever arm, smear, noise, time offset, gyro bias, a middle 5 px off and distortion. Off by more than 3 %: the way is not used.
- **The handrail** gives a distortion only if its bow stays with the picture while the camera turns, not with the rail. Else the distortion is "not known" from it.
- The middle of the picture is not expected from this data.
