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
