# ADR-0009: LiDAR + IMU calibration on a ground vehicle

**Status:** Proposed. Draft of 2026-12-22, completed on 2026-12-24 with the measurements of stages B and C. The owner has answered the three questions
(below). No code is written before the owner has seen the measurements and what follows from them.
**Deciders:** Product/project owner (what the page asks for and shows), engineering (method)

## Context

- A LiDAR is usually on a ground vehicle, and a vehicle hardly turns about two of its three axes (owner, 2026-12). The LiDAR + IMU step asks
  for 0.20 rad/s on the weakest axis, so it refuses such a recording as a whole.
- On the owner's drive UGV_20261007 the turning was roll 0.05, pitch 0.05, yaw 0.19 rad/s (measured by another session, not checked here).
- Refusing is right today: the method takes the rotation from turning rates alone. With one axis of turning they fix where that axis points in
  both sensors, and nothing about the angle around it. The program still computes a full transform; only the validation stops it.
- But part of the answer is there. What open methods do is in [the survey](../evidence/lidar_imu_vehicle_survey.md).

## Decision (proposed)

A **vehicle mode** beside the present one. It calculates what a drive determines, takes the height from the user, and says **"not known from
this drive"** instead of a number for the rest. The user may fill in such a part; it is then marked as given by the user. The present mode and its limits stay as they are.

| Part of the mounting | From | If that is missing |
|---|---|---|
| Tilt (roll, pitch) | The axis the vehicle turns about, seen by both sensors. Works on a constant slope too. Checked against the ground plane in the scans and gravity, on flat ground | Not known: too little turning |
| Yaw | Speeding up, braking and driving curves: the direction of the acceleration in both sensors | Not known: too few changes of speed |
| Lever arm, horizontal | Turning fast, and changes of the turning rate | Not known: turned too slowly |
| Lever arm, vertical | **Two heights above the ground:** the LiDAR's from its scans, the IMU's measured by the user | Not known. Never guessed, never 0 |
| Time offset | Turning rates, as now | Not known |

### How it is calculated

1. LiDAR odometry as now, without the IMU.
2. Tilt, time offset and gyro bias from the turning rates; only the two angles that are determined.
3. Yaw, horizontal lever arm and accelerometer bias **together** from the accelerometer. The present order (whole rotation first, then the
   lever arm with the rotation held) cannot work, because the first step does not know the yaw. The size of gravity is fixed: on flat ground it
   cannot be told apart from the vertical accelerometer bias.
4. Ground plane near the vehicle in the scans: LiDAR height and normal. Vertical lever arm = difference of the two heights.
5. Both halves of the recording separately, as now.

Written from the papers in our own code. No code of the tools in the survey is used: they are GPL, or have no clear licence. The estimators that
camera + IMU shares (`camera_imu/`) keep their behaviour.

### What can be expected

From the calculation in the survey (simulated motion, assumed noise, no systematic errors). The check compares the two halves of a drive, with
limits of 1° and 3 cm. The difference to expect between halves from noise alone:

| Drive on flat ground | 2 minutes | 4 minutes | 8 minutes |
|---|---|---|---|
| Gentle, like the owner's (yaw 0.19 rad/s) | 2.0°, 17 cm | 1.4°, 12 cm | 1.0°, 9 cm |
| Tight curves, braking (yaw 0.5 rad/s) | 0.6°, 4.3 cm | 0.4°, 3.0 cm | 0.3°, 2.1 cm |

Why it is so hard: at 0.19 rad/s, 3 cm of lever arm change the acceleration by 1 mm/s² while turning steadily, far less than an accelerometer's usual bias.

So **the vehicle mode will probably refuse the owner's drive as well**, at least for the lever arm. It has to ask for tighter figures of eight,
braking and accelerating, **and a longer drive**: more than four minutes by this calculation. Real roll and pitch of 0.05 rad/s would help a good
deal (gentle drive, 2 minutes: 0.5°, 5.5 cm) if the odometry follows them; whether it does has to be measured. No new drive should be recorded
on the strength of these numbers alone; the measurements come first.

### What the measurements say (2026-12-24)

15 public vehicle recordings, the present mscal and two open tools, criteria fixed before. Tables: [the runs](../evidence/lidar_imu_vehicle_runs.md).

![What a drive tells about the mounting](../evidence/lidar_imu_vehicle_parts.svg)

| Part | Measured | What follows for the vehicle mode |
|---|---|---|
| Tilt | Repeatable with one tool (0.24° over 7 of 8 tilted Husky bags; 0.38° off-road) | Can be offered as a part of its own |
| Time offset | Repeatable with the same tool (2.2 ms) on the Husky; at its bound off-road | Can be offered, with a check that it is not at a bound |
| Yaw | Repeatable with no tool; licalib differs by 2.4° between the tilted Husky bags | "Not known" unless its own checks pass. On drives like these they would not |
| Horizontal lever arm | Repeatable with no tool; licalib differs by 8.7 cm there | The same |
| Vertical lever arm | Comes from the height typed in | As proposed: from the user's height, marked so |

**From drives like these**, a vehicle mode would give tilt and time, and ask the user for the rest. That is not a statement about every drive: most Husky
bags last 32 to 85 s, and the calculation above already expects 0.6° and 4.3 cm between halves at 120 s with good driving. Whether a longer drive with
tight curves and braking gives yaw and the horizontal arm is not measured.

Two things to settle before the method is built:

- **The LiDAR odometry comes first.** Step 1 above, "as now", lost the vehicle on 5 of the 15 recordings (KI-38). It has to be repaired, or such a
  drive has to be refused, before anything is calculated from it.
- **A tool that ends without an error can still be wrong.** On Y_Outdoors2 one tool ended normally while its answers from three starts differed by 12.8° and
  147 cm.

### Checks

Proposed as checks of their own for the vehicle mode; the limit of 0.20 rad/s of the present mode is not lowered. Limits are set after the
measurements and before the mode is tried on the sequences meant to test it.

- Turning about the vertical axis; changes of the turning rate; changes of speed and side acceleration. Each decides only its own part.
- Halves agree: 1°, 3 cm, 5 ms, as now, for each part.
- Tilt from turning against tilt from ground and gravity: two independent answers to the same question.
- Ground plane found in enough scans, and flat enough.

- To be examined, not decided (2026-12-23, KI-38): the LiDAR odometry's turning against the gyro's, directly. On public vehicle recordings the
  odometry lost the vehicle and its own check did not notice. The limit has to be argued from data, and not from those recordings alone.
- To be examined, not decided (2026-12-24): if the new estimator starts from a guess, run it from several starts. A part whose answer depends on the start is "not known".

A part is "known" when its own checks pass. Requirement 4.12.13 says that a calculated uncertainty never decides; this keeps to it, since the
checks use the motion and the agreement of halves.

## The simple page

Pictures first ([direction.md](../direction.md)); the engine measures, the page draws. It stays a **candidate** step.

**Before:** one choice, drawn: *carried by hand* or *on a vehicle*. For the vehicle one field, with a drawing of where to measure: "Height of
the IMU above the ground". It may be left empty; the page then says that the height will not be known.

**Collecting:** the vehicle from above with the path driven so far, and three marks that fill:

```
        ___                 ↻  Turn                    ███████░░  figure 8
      /     \               ⇅  Speed up and brake      ███░░░░░░  ← do this now
      \  ▣→ /               ⟂  Ground seen             █████████  ✓
      /     \
      \ ___ /               NOT ENOUGH – speed up and brake a few times
```

The marks are the checks above with the same limits. One sentence asks for one thing.

**Result:** the vehicle from the side and from above, with the LiDAR and the IMU in it. Each part is drawn by what is known:

| Drawn | Sign | Words on the page |
|---|---|---|
| Solid line | ✓ | "Known from this drive" and the value |
| Solid line with a ruler | ruler | "From the height you measured" and the value |
| Dashed, no value | ? | "**Not known from this drive.** To know it: turn faster" (or what is missing), and "Enter it yourself…" |

A part that the user enters is drawn like the measured height, with the ruler, and says "**Given by you**, not calibrated". It never gets the ✓.

Under the picture, in words:

| Result | Words | Can be used and exported |
|---|---|---|
| Every part known or given | "Candidate. Given by you, not calibrated: height, yaw" (the parts concerned) | Yes, as a candidate; never "Calibrated" |
| At least one part neither known nor given | "This result is not complete and cannot be used: yaw is not known" | No |

## Alternatives

- **Lower the limit of 0.20 rad/s.** No: the yaw angle and the vertical lever arm would be numbers without a basis, and look like the others.
- **Give the start value or 0 for what is not known**, as the reference tools do. No: nobody can see afterwards which number was measured.
- **Use a GPL tool inside mscal.** No, because of the licence.
- **One optimisation over everything, continuous in time**, as OA-LICalib and its tilted-ground version. More accurate perhaps; far more work,
  and it does not make the unknown directions known. Can follow later if the measurements call for it.
- **Another way of moving the vehicle** (one side over a plank, a short ramp). Slow ramps add little by the calculation, quick rolling more.
  Worth a try as advice, not as a condition.
- **Take the LiDAR and IMU off the vehicle together and turn them by hand.** Works today with the present mode if both are on one bracket.
  Should be offered in the text, since it gives the best result.

## The owner's decision (2026-12-22)

Three questions were put to the owner by the managing session, each with its recommendation. The owner: "依你建議即可，資料要下載很久先擱置吧，可以先著手部屬在jetson。"
(go by your recommendations; the data takes long to download, set it aside for now; the deployment on the Jetson can be started first). So:

1. **The page may ask for the IMU's height above the ground.** It is recorded and shown as a value the user gave, not as calibrated.
2. **An incomplete result may be completed by the user.** Each part filled in is marked as given by the user, and the result can then be used, still
   as a candidate. Parts neither known nor given stay "not known", and such a result is not used or exported. (The draft had proposed never to
   use an incomplete result; then a vehicle result could not have been used at all.)
3. **The recorded drive may be refused**, and a new, longer one with tighter curves and braking may be needed. Checks are not loosened. The exact
   advice comes after the measurements.

## Consequences

- Result records say for each part: known, given by the user (value, date, how it was measured) or not known. Schema change with support for
  reading the old version. A run is sealed, so what the user fills in afterwards is a record of its own that names the run; the run is not edited.
- Exports carry a complete transform only, and say which parts were given by the user. A format with no place for that needs it in a comment
  or a file beside it; to be settled for each format.
- The parts are measured along and across the axis the vehicle turns about. What the user enters has to be asked in directions that can be measured
  on the vehicle, and converted.
- An error in the measured height goes one to one into the vertical lever arm; no check can find it. The same holds for every other given part.
- Accuracy cannot be proven with the public data found: it has no ground truth. A synthetic vehicle scene with a known answer is needed first,
  then repeated drives.
