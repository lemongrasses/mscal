# When new rig recordings arrive

Written at 23:55 on 2026-12-23, before the next recordings exist. What is run, in this order, what each step answers, and where its limits stand. All of it is research: nothing here adopts a calibration, changes a check or makes a recording count.

One script does it: `research/camera_imu/new_recording.py` (it prints its usage). First `. scripts/dev.local.sh`, then `scripts/dev.sh build headless` and `research/camera_imu/build.sh`. Recordings are only read; the script compares the folder before and after.

**Before the first look, write down:** that the copy is verified, the commit of `next`, and which camera calibration is in use (from the workspace's records). Use that program and that calibration for every recording.

| | Step | What it answers | Limits | Time for 170834 (90 s, 1825 pictures) |
|---|---|---|---|---|
| 1 | `count` | Does it count for the choice of the method? Shows no result of a method. **Write the answer down before step 2** | [choice rule](camera_imu_choice_rule.md), section 1: turning 0.2 rad/s, correlation 0.9, IMU support 50 % | 40 s |
| 2 | `methods` | Where the three methods put the camera, and which of their checks fail. Also finds the board once for the steps below | choice rule, sections 2 and 3: they hold only over **at least two** counted recordings: 1 deg, 20 mm, 5 ms; tape within 3.5 cm | 8 min, most of it refined |
| 3 | `look` | Focal length by the accelerometer; M1 at 0.91; T5, the corners at the crossings | Focal length: none, its spread is stated, not proven. **M1: information only,** [KI-42](camera_imu_correlation_measure.md). T5: [half right, -30 %, a tenth newly wrong](aprilgrid_crossing_stated.md) | 40 s |
| 4 | `push` | Only for a recording with and without the push in turns of 30 s: does pushing make the lever arm better? | [the four conditions](camera_imu_push_number.md), last section | 2.5 min (six minutes simulated) |
| 5 | `camera` | For a camera calibration recording: T4, corners at the crossings. Needs the program's own run of it (`run.json`) | [error 30 % lower, focal length within 24 px of 2389](aprilgrid_crossing_stated.md) | 1 min (170211) |

174713 (285 s, 5714 pictures) took 13 min for the refined method alone; count on about four times the times above for such a length.

**Then, in this order:**
1. With two counted recordings of a kind (steady or uneven times): stop after step 1 and the table of step 2, and tell the managing session. Nothing is called a choice before that.
2. A miss stays a miss. No limit is changed, and no further recording is asked for to replace a bad one.
3. A **checkerboard** recording of the same day answers T6: is the crossing's focal length nearer to the checkerboard's than today's corner's? That needs the page's own calibration run and is compared by hand.

**Tried** on 170834 and 170211, whose results were known: the three methods give the afternoon's lever arms (64, 115 and 114 mm), the camera step the same numbers as before. 

The step `push` was tried on a **simulated** recording (made by `research/camera_imu/e67_sim_push.py`; six minutes, a push of 20 cm forward and back in 2 s in every other turn): it finds the turns to the second and reads 0.69 m/s2 (calculated: 0.70) against 0.08. On 170834, which has no such turns, it rightly gives no answer. In the simulation the push does **not** make the lever arm better (2.2 against 2.1 mm from the rest). That is one simulated motion with a perfect camera calibration, so it says nothing yet about the rig.

**How the alternating recording has to be made:** turning all the time, whole board in view; 30 s without and 30 s with the push, seven times each (six are needed). The push: 20 cm forward **and back again, together in about 2 s**, at the slowest 2.5 s. The changes need not be exact.
