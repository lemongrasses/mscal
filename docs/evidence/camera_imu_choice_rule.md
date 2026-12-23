# Which camera + IMU method becomes the default: the rule, before the new recordings

**Proposed 2026-12-23, 15:10, before any new recording exists. The owner decides whether this rule holds, and makes the choice.** The numbers behind it are in [the comparison](camera_imu_comparison.md).

Three candidates: **today** (the default now), **refined** (today's method with its refinement, slower), **gyro attitude** (new). Whatever comes out, **none is removed from the program.**

## 1. Which recordings count

At least **two** recordings, better three, with the camera and the IMU fixed to each other in the same way and the same flat board. A recording counts if all of these hold:

| Asked | Limit | Where the limit comes from |
|---|---|---|
| Turned enough about every axis | 0.2 rad/s | the program's check. The three recordings of 2026-12-22 had 0.06 to 0.12, so none of them counts |
| Camera and IMU turn alike | correlation 0.9 | the program's check |
| IMU without large gaps | at least 50 % of the pairs of pictures have no gap over 0.05 s between them | the program's check |

Both kinds of time count, but are judged apart: **steady**, if camera and IMU are both timed by their own stamps, and **uneven**, if one has to be timed by arrival. The program says which. The share of pictures in which the board was found is written beside each recording (2026-12-22: 69, 39 and 70 %); it has no limit.

**If fewer than two count, nothing is chosen.** The default stays, and the recordings are made again. No limit is lowered to make one count.

## 2. What is measured, and what "holds" means

All three methods run on every recording that counts, with the same program, camera calibration and default settings. Every result is shown, also the bad ones. A method **holds** if all three are true, on every counted recording of that kind of time, at least two:

| | Limit | Where the limit comes from |
|---|---|---|
| It passes its own checks | no mandatory or required check fails | the program. Among them the halves: 1 deg, 20 mm, 5 ms |
| Its results agree from recording to recording | 1 deg, 20 mm; time shift 5 ms | taken over from the check on the halves. The time shift only between recordings timed the same way |
| The camera is where the tape says | within 3.5 cm of (+7, +5, -3) cm in the IMU's axes | the tape is good to 2 cm on each axis, 3.5 cm together. Measured again if the rig is rebuilt |

The checks are the program's as they are today. The second and the third limit are new uses, and they were set **knowing the old recordings**: gyro attitude met both on all three, refined on rig 1 and 3 but not on rig 2. That favours neither on new recordings, but it should be known.

## 3. What follows

First the recordings with steady times. They decide the default:

| Outcome | What is said | Default |
|---|---|---|
| **Today holds** | "Today's method does it with good recordings. There is no reason to change." | today |
| **Refined holds, today does not** (gyro attitude or not) | "Today's method does it with its refinement. No new method is needed for good recordings." | today's method, refinement switched on |
| **Only gyro attitude holds** | "Only the new method gives results that repeat and pass on good recordings." | gyro attitude |
| **None holds** | "No method can be used on these recordings. The cause is looked for first." | stays; no result is used |

**A tie goes to today's method**: on the public recordings its refined form was nearer to the reference in the lever arm every time (its plain form on TUM-VI, not on EuRoC), and it has been in use.

Then the recordings with uneven times, if there are two. They do not change the default:

- **Only gyro attitude holds there:** it is recommended for such recordings, by name. Better still are steady times.
- Otherwise: no recommendation.

**Two cases go to the owner without an outcome from the table:**

- Methods that hold but differ from each other by more than 1 deg or 20 mm. At least one is wrong, and the recordings do not tell which.
- Refined fails only the check on the scale. That scale is not its own but that of its first step. The check still counts as failed, and nobody may call it passed; but gyro attitude is not made the default by that alone.

## 4. What this rule cannot decide

- **Which method is nearer to the truth.** There is no truth on the rig. A method can repeat itself and be wrong, and the tape sees only errors of centimetres.
- **Errors that all recordings share:** one camera calibration (its focal length is in question) and one board (the AprilGrid is probably bent). They move all methods, not necessarily by the same amount.

For that it would take a mounting whose true position is known to a millimetre or so, from a drawing or a measuring machine, and a camera calibration confirmed with a second, flat board.

## 5. When it was fixed

All limits stand here before a new recording was made. They are not changed after one has been looked at. If one turns out to be unusable, that is written down with the time, and the choice waits for further recordings. Which recordings count is settled from section 1 before any method's position is read.

## 6. Clarified before any new recording was on the PC (2026-12-23, 16:58)

By the managing session; the owner may read it otherwise. No limit changes.

1. **Steady and uneven.** "Their own stamps" are the times the program reports as the stream's own: the stamps in the messages, as the driver gives them. A recording is uneven when the program reports "timed by arrival" for the camera or the IMU.
2. **Camera calibration:** the one in use in the owner's workspace when the recordings of step 2 were made, the same for all methods and recordings. That is the checkerboard result of step 1 of that day if it passed and the owner pressed "Use this result", otherwise the one with 2424 px. Which it was is read from the
   workspace's records. Calibrations from the AprilGrid are not used for the choice. *(Added 2026-12-23, 17:30, before any recording that counts:* if the one in use is from the AprilGrid, the choice uses the checkerboard calibration last in use before it.*)* Another calibration may be shown as an extra row, marked "not for the choice".
3. **Program:** `next` as it stands when the recordings arrive, with default settings (tags at the picture's edge kept). Its commit is written down before the first look.
4. **Which recordings count** is found with `research/camera_imu/e41_which_count.py`, which shows no result of a method. It is run on an old recording once before it is used on a new one.
