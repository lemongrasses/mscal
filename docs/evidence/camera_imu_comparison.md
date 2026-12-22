# Camera + IMU: today's method and "gyro attitude" side by side

**Begun 2026-12-23, not finished.** The owner chooses between the two methods from this document, after new recordings. It does not choose. The full tables, both methods on every dataset, come from the
C++ program once "gyro attitude" is built in it. **Every number below is from the Python reference** (`research/camera_imu/e36_bad_triples.py`), not from the program; all cases are in
[the hand-over](camera_imu_gyro_attitude_handover.md), section 4 C.

## What does not speak for "gyro attitude"

1. **On TUM-VI today's method is nearer to the published reference**, by about 1 to 2.5 mm, in every case but the one with 4 px of noise. The cause is not known. (Dataset replay.)

   | TUM-VI, lever arm from the reference | today's method | gyro attitude |
   |---|---|---|
   | untouched (middle of published and own intrinsics) | **2.0 mm** | 3.1 mm |
   | 5 % wrong pictures | **0.9 mm** | 3.4 mm |
   | losses of rig 1 | **3.2 mm** | 4.2 mm |
   | both | **3.6 mm** | 4.4 mm |
   | 4 px of noise | 4.5 mm | **2.3 mm** |

2. **With wrong pictures and rig 1's losses together, its two halves on EuRoC disagree by 14.2 mm.** That is its worst case with a reference. An earlier form of the method, which left bad triples out,
   had 9.5 mm there; it was given up because a turn of 0.05 deg could move its lever arm by 6.2 mm (now 0.9 mm at most). Today's method has 37.8 mm in the same case. (Dataset replay, one case.)
3. **The test with bad data is small:** one kind of wrong picture (all corners 10 to 30 px off in one direction), one share (5 % of the pictures), 1 to 4 seeds or sessions per case. Other mistakes are not tried.

## Still to be written

- Both methods on every dataset, from the program: distance from the reference, halves, shift, scale, time needed.
- What each is better at, and for which recordings.
- The rig's recordings, for agreement with themselves only; they have no truth.
