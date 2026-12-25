# How to record step 2 (camera + IMU): the recipe as it stands

**This is the only place that holds it.** The owner's checklist and the page's pictures are made from this text. A later result changes it here first, with a line under "Changes".
State: 2026-12-25, 16:34. For the rig's camera (1920x1200, about 2400 px) and the AprilGrid of 0.50 m. **Nobody has tried it on the rig in this form.**

## The recipe

**Before**
1. **Exposure as short as the light allows**, fixed in the camera's driver. More light if the board gets too dark. The board's white should be clearly below the maximum, about 200 to 230 of 255.
2. **Leave the board file as it is** (small squares "separated").
3. **Stand 2.5 m from the board, measured with the tape.** Not nearer.

**During, two minutes in all**

4. **Circle, 10 s.** Stay on the spot and point at the middle of the board. Let the middle of the view draw a circle around it, 28 cm from the middle, which is just past the board's edge (6.5 deg). Once round in 1.2 s, and not slower than 1.5 s. The whole board stays in the picture.
5. **Roll and push, 7 s.** Roll the rig left and right like a steering wheel, 15 deg to each side, there and back in 2.7 s. At the same time push it forward and pull it back, 20 cm from end to end, there and back in 2 s, not in step with the roll.
6. **Repeat 4 and 5** until the two minutes are over, circling the other way round each time. Do not stop in between, and do not stand still before **Stop**.

Not needed: walking around the board, or slanted views (reasoned: in step 2 the camera's values are held; slanted views belong to step 1).

## What each part rests on

| Part | Measured (real recordings) | Calculated (geometry only, no noise, nothing solved) | Simulated | Only reasoned |
|---|---|---|---|---|
| Short exposure | The rig's edges are 2.4 to 3.1 px wide. Boards surely inside the picture and moving 1000 to 1500 px/s in it were found in 12, 75 and 97 of 100 pictures on 12-22, in 99 to 100 on 12-24 ([here](turning_words.md)) | 1.5 px of blur for each millisecond at 35 deg/s | With the pictures lost by blur as in recording 3 of 12-22, 19 of 20 sessions met the checks looked at; as in recording 1, 8 of 20 | "200 to 230" is a round number well below the maximum |
| Not overexposed | Pictures at the limit have their corners 0.05 to 0.12 px further inside the tags; **not shown to be why step 2 failed**, EuRoC is overexposed and passes | | | |
| Board file as it is | "Not separated" gave a lower correlation in all three recordings | | | |
| 2.5 m | The last three were made from 1.83 to 2.06 m, and the board was cut in a third to half of the pictures | Whole board with the guide's circle: 100 % from 2.5 m, 99 % from 2.3, 95 % from 2.07, 86 % from 1.83. With a hand twice as unsteady 97 % from 2.5 m | | |
| Circle of 6.5 deg in 1.2 s | In the last three the view was swung 13 to 18 deg, twice as wide. The page's own small moving camera showed 20 deg to each side in 2 s then, three times as wide as this circle; whether the rig was swung so wide because of it cannot be told. The circle moves the board 1430 px/s in the picture (calculated); up to 1500 nearly every board inside was found on 12-24, above that 84 to 88 of 100, over 2500 27 | Weakest turning 0.27 rad/s in 1.2 s, 0.22 in 1.5 s, **0.19 in 1.8 s**; 0.20 is asked | 0.255 rad/s with lost pictures | That a person can hold it |
| Roll of 15 deg | | It gives the third axis; it cannot replace the circle | In all sessions above | |
| Push of 20 cm from end to end | | Only a change of the distance tells a wrong focal length from a wrong place of the camera | Without the push 0 of 20 met the checks, because of the scale; with it 19 of 20 (90 s). With three times the noise 9 of 20, and 11 with 40 cm from end to end | |
| Two minutes | | Longer does not make up for turning too slowly | 120 s: 19 of 20, and 16 with three times the noise (push of 40 cm from end to end) | |

The simulation knew no boards cut by the picture's edge, no real blur and no uneven clock. It says which movement is better, not that the next recording passes.

## What it does not promise

- That the recording passes its checks, or that the result can be used.
- A better focal length. From 2.5 m one px of focal length moves the camera's place by 1.05 mm, and the three calibrations differ by 46 px. That needs step 1 again.

## Where the numbers come from

[The rig's recordings of 12-24](rig_recordings_20261224.md) (`e82`, `e83`, `e85`, `e86`), [the simulation of 12-22](camera_imu_live.md) under "How to turn the rig", [the push](camera_imu_push_number.md), and the [guide](../guide/collect.md), whose numbers these are.

## Changes

| When | What moved | Why |
|---|---|---|
| 12-25, 13:40 | First version. Replaces what was said in messages at 07:36 (walk around the board, 2.3 to 2.6 m) and 13:35 (circle of 5 deg) | Walking cannot turn the rig fast enough; 5 deg leaves a slower hand no room |
| 12-25, 14:28 | The recipe itself: nothing. Two measured lines added, for the exposure and the circle | Which boards are lost in fast turning was looked at again ([here](turning_words.md)) |
| 12-25, 16:34 | The recipe itself: nothing. One line added for the circle: what the page's small camera had shown | Found when the page's pictures were made from this recipe. Since 371aef0 they show it |
