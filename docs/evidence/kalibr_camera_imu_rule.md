# The rule: do step 1 and step 2 give what Kalibr gave on a camera + IMU recording?

**Closed 2027-01-01, 05:35, before any lens or any camera + IMU was solved from this recording.** Nothing below changes afterwards. A *reference-tool comparison* for step 2, and a second point for
[KI-63](../known-issues.md) after [the first](kalibr_comparison_result.md).

**The recording:** the owner's, July 2021, 19.2 s. Camera 640 x 480, mono8, 575 pictures at 29.9 Hz; IMU 1924 samples at 100 Hz. No gap, no stamp repeated or going back. 6 x 6 AprilGrid, 66 mm, spacing 0.3030: here **the file Kalibr was given is known**.
**Kalibr's result:** lens fx, fy 436.82 ± 2.5, 435.61 ± 2.3; middle 316.64 ± 0.9, 240.07 ± 1.5; k1, k2, p1, p2 0.0246, -0.0157, -0.00001, -0.00225. Camera to IMU: rotation, arm about 45 mm, time -1.86 ms, **without any error stated**.
The turning is moderate, 0.24, 0.17 and 0.08 rad/s (RMS, IMU axes x, y, z; looked at before).
Kalibr is a reference here, not the truth: it takes the board as flat, too.

**Looked at before:** the stamps and counts, and Kalibr's files. The judging script was tried on known shifts of Kalibr's own result. **I expect:** step 1 open (short, few pictures), rotation agrees, arm open.

**The program:** 71f3914. Its code for step 1, step 2, the board search and reading a dataset is the one on `next` (d8ce10c, compared). Default settings, print left to the program. The bag was turned into the program's folder form by a small script and read back: 575 pictures and 1924 IMU rows, every value and stamp equal, median |a| 9.778 m/s².

## a. Step 1

As in [the first comparison](kalibr_comparison_rule.md): Kalibr, the program, and my research solve on all pictures. Limits in px are halved, for a picture half as wide.

| | Agrees | Differs, and by more than twice the error |
|---|---|---|
| Focal length | within 0.2 % | 0.4 % or more |
| fx / fy | within 0.1 % | 0.2 % or more |
| Middle, x and y each | within 1.5 px | 3 px or more |
| Distortion | within 0.25 px | 0.5 px or more |

- "Agrees" also asks for an error no larger than its limit. Everything else is open. All together: agrees if all do, differs if one does.
- **The error against Kalibr:** Kalibr's own ± and the spread of 20 choices of 50 even pictures together (root of the squares). The spread alone would be too small: 50 of 575 pictures leave little to choose. For fx / fy the spread alone,
  since Kalibr's ± for fx and fy move together. Which pictures Kalibr used is not known.
- **So the focal length cannot come out as "agrees" here:** Kalibr's ± is 0.55 %, over the limit. Only "differs" (from about 1.1 %) or "open" are possible. Shown beside it: how many times Kalibr's ± the program lies away.
- Errors from blocks are from blocks of 2 s here, not 10.
- **Was the board bent in 2021?** The program's `board_shape`: *yes* at 3 mm or more along the rows, more than twice its error, and the middle towards the camera, as on the rig; *not by 3 mm* if the value and twice its error stay below; otherwise open.
  It has been misled before (KI-23), so a yes is a hint. **The rig's board or not:** its mark is 2 mm narrower at tags 30 to 35 (ruler). *Likely* if the research solve gives 1 mm or more there and more than twice its error; otherwise open.

## b. Step 2

**Four runs:** the default method (`camera_imu.accel_lever_arm`) and the second (`camera_imu.gyro_attitude`), each with step 1's own lens and with Kalibr's. **The default with step 1's own lens decides,** since that is what a user gets. If step 1 does not pass, its lens is given from outside, and that is said.

| | Agrees | Differs, and by more than twice the error |
|---|---|---|
| Rotation | within 0.3° | 0.6° or more |
| Arm: the camera's place seen from the IMU, distance | within 10 mm | 20 mm or more (the program's own limit between halves) |
| Time offset | within 1 ms | 3 ms or more |

- **The error:** half the distance between the two halves of the recording, the **largest of the four runs**, since two halves can be alike by luck. For the arm at least the program's own figure (three times it for the second method, which says itself that it is 2 to 3 times too small).
  Times 1.4, because Kalibr states none and its share is taken as the same: an assumption.
- "Agrees" and "open" as above.

**Passing and agreeing are two questions:**

| | Agrees with Kalibr | Differs | Open |
|---|---|---|---|
| **Passes its checks** | step 2 confirmed on this recording | **the bad case:** passed, and one of the two is wrong | not decided |
| **Fails a mandatory or required check** | the refusal throws away a recording Kalibr could use; which check is named. One recording is no ground for changing a limit | the refusal is right, or Kalibr is wrong | not decided |

- **"Inconclusive"** is not a pass. With a lens from outside the program can say no more than that (area of use); for those runs the other checks are read one by one.
- If the two lenses give different answers, the lens decides the outcome; that is said.

## c. The rig

Only what shows by itself: this recording's distance scale and correlation beside the rig's of 12-24 (scale off by 0.085 and 0.074, correlation 0.80 and 0.84). One recording of another camera and IMU proves nothing about the rig.

No answer changes a default, a limit or a calibration.
