# What makes the turning error of the rig grow over seconds: the plan, written before anything of it is computed (2026-12-23, 14:57; accepted by the managing session as written, 2026-12-23, 15:00)

**A lead, whatever comes out.** It was found by looking at stored data after the second simulated set had been stopped ([the comparison](camera_imu_comparison.md), "How it went"): the turning between two pictures against the gyro's is
0.05 to 0.09 deg from one picture to the next on the rig, and 0.41 to 0.54 deg at 8 s apart. Nothing in use changes by it: the intrinsics with 2424 px stay until the owner has recorded again. Rig data, replay, no truth, and simulation with truth, each named.

**Data, only read:** stored corners and IMU samples of rig 1 to 3 (2026-12-22, AprilGrid); simulated session 21 (errors that follow the pose) and session 13 (independent errors, 20 pictures with cut tags). **There is no checkerboard recording with a usable IMU**: the recordings of
2026-12-11 are camera only. So this cannot compare the two boards. Corners of tags nearer than 4 px to the picture's edge are left out (KI-35). The stored corners still have the half pixel of KI-18, everywhere alike.

**What is expected of each cause.** Not all are as simple as they look:

| Cause | Follows | Axes |
|---|---|---|
| Gyro bias not fitted, or drifting | the time | any |
| Gyro scale error | the net angle turned | any, each axis of the IMU by itself |
| Focal length wrong | the net angle, and the way it was turned | across the picture, not the optical axis |
| Lens model or bent board | the pose; comes back with it | mostly across |
| Time shift that wanders | the turning speed | any |

*A focal length wrong by x % does not make the camera turn wrong by x %.* If the camera turns on the spot, the board moves across the picture and the pose takes that angle wrong by x %. If the camera goes round the board and keeps it in the middle, the angle comes from how the board is
foreshortened, and that hardly depends on the focal length. So the size to expect is between 0 and x %, by the motion. It is **calculated for each recording from its own poses**: exact corners made from them, solved with the focal length wrong by a known amount.

**Steps**

1. **Angle or time.** Pairs of whole and of all boards, 1 to 160 pictures apart. The error against the net angle turned (by the gyro) and against the time between, each with the other held: a table of the middle error in four classes of angle by four of time, the classes fixed now: 0 to 2, 2 to 5, 5 to 10,
   over 10 deg; 0 to 0.25, 0.25 to 1, 1 to 3, 3 to 8 s; and the partial rank correlation of each. "Follows" one: its partial correlation is at least 0.2 and at least 0.1 above the other's, on at least two of the three recordings.
2. **Scale by axis.** Turning vectors of the pair in camera axes (x and y across, z along the view), pairs 0.5 to 2 s apart. Fitted at once, robustly: three scales, three biases, a small rotation between camera and IMU, the time shift. Intrinsics in use. Uncertainty: 95 % range from 200 repeats with blocks of 10 s.
3. **The focal length moved** from -12 to +12 % in steps of 1 %, fx and fy together, everything else as it is, poses solved again from the stored corners, step 2 again. Wanted: where the scales of x and y are 1. Beside it the error at 8 s apart.
4. **First of all, before 1 to 3 on the rig:** steps 2 and 3 on both simulated sessions, with the focal length given wrong by +10 % and by -10 %. It must show the scales calculated beforehand from exact corners within 0.01, z within 0.01 of 1, and the grid must give back the true focal length within 2 %.
   **If it does not on session 21 or on session 13, I stop and report.** The width of the answer: the range of focal lengths whose x and y scales have 1 inside their 95 % range.
5. **The floor.** The maker's manual gives a gyro scale error under 0.1 % and a non-linearity under 0.1 % for the OpenIMU300ZI-class sensor ([manual](https://docs-aceinna-openrtk.readthedocs.io/en/latest/300ZI/imu-sensors.html)). **For the rig's OpenRTK330 itself I found no figure**: its page in the
   same manual names the IMU inside (OpenIMU330) and gives none. Taken as the floor: 0.2 %. A focal length that would move a scale by less than that cannot be told on that recording. The bandwidth of the gyro (5 to 50 Hz, a setting) is not known for the rig either.

**What will be written for each outcome.** A scale "differs from 1" if 1 lies outside its 95 % range and it is off by more than 0.002, to the same side on at least two of the three recordings. "Gone" means that the middle error at 8 s apart falls by at least half.

| Outcome | What is written |
|---|---|
| Follows the angle; x and y differ from 1, z does not; gone at one focal length, the same within its width on at least two recordings | "The rig's pictures and the gyro agree at a focal length x % from the one in use (width). A lead for the two boards' disagreement; a wrong lens model or a bent board could look alike" |
| The same, but the growth is not gone | "A focal length x % away explains part of it, from a to b deg; the rest is not explained" |
| All three axes differ from 1 by the same amount | "The gyro's scale, or the timing; not the focal length" |
| z differs, or x and y differ from each other | "Not a focal length alone" and the numbers |
| Follows the time; no scale differs from 1 | "A bias that drifts, or another error that grows with time; not the focal length" |
| Follows neither, or the recordings contradict each other | "None of these explains it", with the numbers |
| The expected size is under the floor on a recording | "This recording cannot tell", and it does not count for either side |

No focal length found here is put into use, and no result of the methods is corrected by it.

## Details of step 4, fixed before its first number (2026-12-23, 15:01)

Open in the plan and settled here. Script: `research/camera_imu/e39_error_growth.py`. They are not changed after a result; the same go for the rig.

- **What was known before:** this is not the first look at the focal length on the rig. [The methods page](camera_imu_methods.md) has it from the distances along the view (rig 3: 1.15 % too long, rig 1: 1.0 %; "a lead, not proven"), and results with one 1.2 % shorter. The turning by axis has not been looked at.
- **Edge:** a tag with any corner within 4 px of the picture's edge is left out whole. A picture needs 16 corners after that.
- **Pairs:** each picture with those 0.5, 1.0, 1.5 and 2.0 s later, to within 25 ms.
- **Fit:** camera turning = scale x gyro turning, by axis of the camera at the first picture. Huber, its size fixed at 0.3 deg for each axis. It starts 0.5 deg off about each axis, 5 ms off, and with no bias, not at the truth.
- **What to expect** is calculated with the same pairs, corners and unknowns; only the corners are exact, and the turning of the poses they were made from stands in for the gyro's. It is written to a file before anything is measured.
- **Reading the grid:** x and y each have to be 1 at exactly one place, straight between the steps, and each within 2 % of the truth. The grid goes from the wrong value given, so the truth is at -9.1 % (given +10 %) and +11.1 % (given -10 %). No crossing, or more than one, is a fail. A range that reaches the grid's end is open there; the grid is not widened.
- **An empty check is called one:** if the scales to expect are within 0.02 of 1, "within 0.01 of the expected" says little, and only the 2 % counts as evidence.
- Session 21's errors follow the pose and may look like a scale. If it fails by that, it is a stop.

## Step 4: stopped (Simulation, 2026-12-23, 15:04)

**Session 13 passes, session 21 does not. Both had to. So by the plan nothing of steps 1 to 3 is computed on the rig.** Script and limits as committed in 9fb346c, before the first number; nothing changed since.

Beforehand: solved again with the focal length unchanged and no corner left out, all stored poses come back to within 0.023 deg. No pose turned over (more than 15 deg) at +-10 %.

| Session | Focal length given | Scales x, y, z | Expected | Within 0.01 | x and y are 1 at | Truth | Within 2 % |
|---|---|---|---|---|---|---|---|
| 13, independent errors | true | 1.0018, 1.0008, 1.0000 | 1 | - | - | - | - |
| 13 | +10 % | 1.0611, 1.0581, 1.0000 | 1.0578, 1.0555, 1 | yes | -9.32, -9.19 % | -9.09 % | yes |
| 13 | -10 % | 0.9197, 0.9208, 1.0000 | 0.9191, 0.9206, 1 | yes | +10.83, +10.98 % | +11.11 % | yes |
| 21, errors that follow the pose | true | 0.9996, **0.9905**, 1.0003 | 1 | - | - | - | - |
| 21 | +10 % | 1.0552, **1.0423**, 1.0003 | 1.0559, 1.0548, 1 | **no**, y is 0.0125 off | -9.03, -7.71 % | -9.09 % | yes |
| 21 | -10 % | 0.9168, 0.9135, 1.0003 | 0.9180, 0.9199, 1.0001 | yes | +11.19 %, **y nowhere up to +12 %** | +11.11 % | **no** |

- **What works:** a focal length wrong by 10 % is seen clearly: 5.5 to 8 % in x and y, nothing in z. Where the errors are independent from picture to picture, it is given back to within 0.3 %.
- **What does not:** in session 21 the turning about y is 1 % too small with the *true* focal length. That alone looks like a focal length 1.4 % wrong on that axis. The likely cause is the errors that follow the pose, the one thing put into this session on purpose; it was not tested by itself.
- **The stated range does not warn of it:** for that y scale it is 0.989 to 0.992, and the truth, 1, is outside. Drawing blocks again does not see an error that comes back with the pose.
- The second fail is partly the grid's end: y was still rising at +12 %. The first one does not depend on the grid.

**What it means for the rig:** its errors follow the pose too. A scale 1 % from 1 there could be the focal length or could be this, and the measure cannot tell which; the plan's limit of 0.002 with its 95 % range would have called it a finding. The lead of about 1 % on the methods page can therefore
be neither supported nor refuted this way. An error of many per cent would be seen. What makes the rig's error grow over seconds stays **open**.

## Decided after the stop (managing session, 2026-12-23, 15:05)

1. **Steps 2 and 3 are closed, and the measure is not repaired.** The focal length is answered by the two boards solved together and by the owner's new recordings, not by the gyro. Two things stay from step 4: a focal length wrong by 10 % is seen clearly, and errors that follow the pose bias the measure by about 1 %.
2. **Step 1 alone is opened again.** The plan had the stop before steps 1 to 3; this departs from it, by the managing session's decision **after** the stop. The reason: step 4 failed for the fit of the scales. Step 1 does not use that fit but the pair error, which was measured the same way on the rig
   and in the simulation before. The classes and the limit of "follows" stay as in the accepted plan. Rig 1 to 3, and beside them sessions 13 (independent errors) and 21 (errors that come back with the pose), so that the table can be read. Nothing else is opened, and no further step follows from it.
   It is a description and names no cause by itself.

**Details of step 1, fixed before its first number (15:06)**, script `research/camera_imu/e40_angle_or_time.py`:

- Pairs 1, 2, 3, 5, 7, 10, 14, 20, 28, 40, 57, 80, 113 and 160 pictures apart (0.05 to 8 s, even steps in ratio), each to within 25 ms of the nominal time. The last class of time takes the few milliseconds over 8 s.
- Edge as in step 4: tags within 4 px left out whole, at least 16 corners, poses solved again.
- Rotation, bias and shift: those the comparison used for its pair errors; for the rig the gyro attitude's own result, for the simulation the truth. The rig's were fitted to the same pictures, which can only make its error look smaller.
- A class with fewer than 100 pairs shows no number. All boards and whole boards (144 corners) each get a table; **the verdict is read from all boards**, whole boards beside it.
- Already known: the error against the pictures apart, without the angle (the comparison, "How it went"). Not known: the angle.

## Step 1: on the rig the error follows the angle, not the time (15:06; Rig: replay, no truth; sessions: Simulation)

Run as committed in ff39bbf. All boards, partial rank correlation, the other held:

| Recording | With the angle | With the time | By the plan's limit | Whole boards: angle, time |
|---|---|---|---|---|
| Rig 1 | **+0.62** | -0.06 | **angle** | +0.70, +0.08: angle |
| Rig 2 | **+0.78** | -0.34 | **angle** | +0.64, -0.26: angle |
| Rig 3 | **+0.50** | +0.08 | **angle** | +0.36, +0.26: angle, by 0.003 over the limit |
| Session 13, independent errors | 0.00 | 0.00 | neither | +0.01, 0.00: neither |
| Session 21, errors that follow the pose | +0.15 | +0.03 | neither | +0.41, +0.16: angle |

Three of three, two were asked for. The middle error in deg, all boards (pairs in the class; "-": under 100):

| Recording | Turned, deg | 0 to 0.25 s | 0.25 to 1 s | 1 to 3 s | 3 to 8 s |
|---|---|---|---|---|---|
| Rig 1 | 0 to 2 | 0.039 (6190) | 0.033 (3153) | 0.041 (1099) | - |
| | 2 to 5 | 0.259 (1452) | 0.133 (2518) | 0.172 (1511) | 0.257 (542) |
| | 5 to 10 | 0.305 (388) | 0.339 (1790) | 0.269 (2029) | 0.291 (1655) |
| | over 10 | 0.411 (157) | 0.598 (2183) | 0.687 (4064) | 0.692 (3938) |
| Rig 2 | 0 to 2 | 0.068 (5665) | 0.051 (3775) | 0.058 (2075) | 0.093 (754) |
| | 2 to 5 | 0.601 (580) | 0.260 (1222) | 0.209 (1092) | 0.165 (1129) |
| | 5 to 10 | 1.276 (455) | 0.597 (525) | 0.402 (594) | 0.488 (576) |
| | over 10 | 1.678 (447) | 1.509 (1637) | 1.164 (2247) | 0.981 (2258) |
| Rig 3 | 0 to 2 | 0.063 (3019) | 0.085 (1304) | 0.116 (746) | 0.268 (247) |
| | 2 to 5 | 0.170 (1205) | 0.192 (1523) | 0.222 (1324) | 0.288 (766) |
| | 5 to 10 | 0.291 (331) | 0.299 (1364) | 0.302 (1402) | 0.389 (956) |
| | over 10 | 0.537 (256) | 0.559 (1765) | 0.633 (2356) | 0.663 (2055) |
| Session 13 | all classes | 0.300 to 0.312 | 0.303 to 0.337 | 0.308 to 0.312 | 0.300 to 0.316 |
| Session 21 | all classes | 0.094 to 0.110 | 0.135 to 0.149 | 0.103 to 0.164 | 0.106 to 0.156 |

- **The error does not grow by waiting.** With less than 2 deg between the pictures rig 1 has 0.04 deg after 1 to 3 s as after a tenth of that, and rig 2 less than 0.1 deg even after 3 to 8 s. With more than 10 deg it is 0.4 to 1.7 deg within any time. "It grows over seconds" was the angle, which grows with the time in these recordings (+0.53 to +0.68).
  Rig 3 is the exception in part: at under 2 deg it does rise, from 0.06 to 0.27 deg.
- **In rig 2 it is also the speed.** For the same angle the error is the larger the *shorter* the time (5 to 10 deg: 1.28 deg within 0.25 s, 0.49 deg after 3 to 8 s). That is what a time stamp that is not steady, or blur, would do; rig 2 has its pictures timed by arrival because the camera's stamps jump. Seen in the table afterwards, not a rule fixed before.
- **What cannot be kept apart here:** few degrees between two pictures mostly means the rig stood still, so the same picture and no blur. "Follows the angle" therefore covers the pose, the lens, the board, the focal length and the turning itself. **It names no cause.** What it speaks against is a gyro bias that drifts as the main reason.
- **Whole boards** have a half to a quarter of the error of all boards at over 10 deg, the same picture otherwise.
- **The simulation does not have this.** Session 21 at over 10 deg: 0.15 to 0.16 deg, the rig 0.4 to 1.7.
- *Not the numbers of the comparison document:* 8 s apart is 0.515 / 0.504 / 0.461 deg here and 0.430 / 0.539 / 0.406 there. Checked: there pairs were counted in pictures found, up to 1.3 times the time, so stretches with lost pictures drop out; here by the time. The 4 px at the edge change it by 0.011 deg at most.
