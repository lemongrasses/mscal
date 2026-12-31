# Guide: collect and calibrate on the simple page

Start **mscal** from the menu, or `mscal-gui` in a terminal. Results and recordings go to `~/mscal-calibration`.

1. **1 Camera.** Press **Start collecting**. The first time, say which board you have (inner corners, not squares, for a
   checkerboard). It is drawn beside the form as you type it: count its squares or tags on the real board, and hold a ruler to the size
   that is written under it. With a wrong count a checkerboard is rarely found or not at all, and an AprilGrid is found but does not fit: the count matters.
   If the ruler finds another scale one way than the other, press the small button with the measured board beside the square size and type the two
   distances the picture then shows, from the first inner corner to the last ([more](getting-started.md)).
   Show the board in the middle, in every corner, near, far and tilted, and hold it still for a moment each time. Pictures are taken
   by themselves; the page says what to do next. Every picture is recorded (about 2 GB a
   minute from a large camera) and the best ones are chosen when you stop, so stop when it is enough.
   On the picture, the hatched places have not seen the board yet, the orange arrow goes to the place that is missing, and
   the green circle has to grow to the dashed one.
2. When it says **ENOUGH** (it beeps once), press **Compute**. If the result **Passed**, press **Use this result**.
   Then record step 1 a second time: the page compares [the two focal lengths](#step-1-recorded-twice).
3. **2 Camera + IMU.** Fix the board, point the camera at it, press **Start collecting**, and turn the rig back and forth
   about every axis for two minutes with the board in view ([how to turn it](#how-to-turn-the-rig-in-step-2)). Keep turning until you press
   **Stop**. Then **Compute** as before. Set a short, fixed exposure in the camera's driver first. Under the picture, a ring around each of the IMU's axes fills as you turn about it
   enough; the axis to turn about now is bright orange, with ⟲⟳ beside it. A ring is full when its bar is. After you have turned about two axes, a
   small moving camera at the right shows what that turn is on your rig: **nod up and down** (the lens goes up and down), **turn left and
   right** (it goes from side to side) or **tilt sideways** (the rig rolls about the way the camera looks). It stands before a board, and the orange mark on
   the board shows how far to turn: over the board and just past its edges, there and back in 1.2 s. When the page asks you to turn **less far**, the swing that is
   too wide stands beside it as a pale dotted line, crossed out at both ends: turn as far as the orange mark, and as quickly as it does. Slower does not help. No
   moving camera while an axis is
   orange: mscal cannot tell yet which turn that is. The axis is still asked for.
   The same place shows the other things the page asks for while you collect: the turns one after the other with a rest between them (one axis
   at a time), one after the other without a rest (keep turning until the time is full), or a camera whose view draws a circle on a board and then
   tilts (keep the board in the middle of the picture). When it is ENOUGH but the rig was hardly moved, a camera is pushed there in front of a board:
   push it **forward and back**, **left and right** and **up and down** while you keep turning. It is an example of all three: mscal does not
   know which of them is missing. The note beside it looks mainly at up and down today (KI-40), so it can stay after you pushed the other two
   ways well. Do not push without turning because of it: that lowers what the turning has reached. After **Stop** nothing moves there.
   **too near: step back** under the picture means that there is no room for the circle beside the board, though all of it may be in the picture still. Step back
   until the board is no larger than the four orange corners in the middle of the picture; the distance stands there too. How far away the board is now stands
   in the grey line with the seconds. That is no tape measure: it is worked out from how large the board looks, with its size from the board file and the camera
   calibration in use. No check looks at it.
   Keep the board inside the picture. Where an AprilGrid goes over an edge, that edge turns orange: a thin line with one arrow while enough of the
   board is left, a broad band of arrows when it is too little, with **only part of the board** under the picture. Point the camera that way, make the
   turns smaller, or step back. Two thirds of the tags are enough. When less than that is there again and again, the page asks for the board in the
   middle before it asks for more turning. A checkerboard has to be whole and has no such marks yet.
   A sun with a scale and **light to spare** under the picture: half or more of the board's white is at 250 to 255, the most a picture can hold, so the
   exposure can be shorter. The mark on the scale is the board's white now, the frame is where it should be, at about 200 to 230. Press **Stop**, shorten the
   exposure in the camera's driver and start again: the time of the pictures depends on the exposure. Why: at 35 degrees a second each millisecond of exposure
   blurs the picture by 1.5 px (calculated), and in four of seven recordings of the rig a board inside the picture was found less often the faster it moved
   there. That the exposure made a recording fail is not shown: a public recording with such light passes. It is a hint and changes no result.
4. **3 LiDAR + IMU** (from a recording for now: choose it in **Settings…**; a ROS 2 bag is
   [converted first](rig-recording.md#a-bag-with-a-lidar)). Record where walls and corners are around the
   LiDAR, turning the rig back and forth about every axis and starting and stopping the turns, for half a minute or more.
   The picture shows the newest scan from above, with the same rings as step 2. How the IMU lies on the rig is not known here, so the small
   moving picture beside them shows the IMU's own axes instead of a camera: a turn about one of them, faster, one after the other, or with stops. Its result is a **candidate**: it can pass
   its checks, but its accuracy is not formally accepted. The page says "Passed, as a candidate" and **Use as a candidate**,
   and never "Calibrated". It does not need step 1.

### How to turn the rig in step 2

For a board of about 0.5 m and the 1920x1200 camera. Worked out from three recordings of the rig and a simulation; nobody has tried it yet.

1. **Light and exposure first.** Blur is what loses the board. Use the shortest exposure that still shows the board clearly, and more light.
2. **Stand 2.5 m from the board**, with the board in the middle of the picture. That is for this rig's lens and board: before you start, the page shows the
   distance for the camera calibration and the board in use.
3. **Circle for 10 s.** Let the camera's view draw a small circle around the middle of the board, about as big as the board itself. The whole board stays in the picture.
4. **Tilt for 7 s.** Roll the rig left and right like a steering wheel, and at the same time push it forward and pull it back.
5. **Repeat 3 and 4 for two minutes**, circling the other way round each time. Do not stop in between, and do not stand still before **Stop**.

| | how far | how fast | share of the time |
|---|---|---|---|
| Circle (nodding and left-right together) | 6.5 degrees to each side | once round in 1.2 s | 60 % |
| Sideways tilt | 15 degrees to each side | left and right again in 2.7 s | 40 % |
| Push during the tilt | 20 cm from end to end, 10 cm to each side of the middle | forward and back again in about 2 s, not in step with the tilt | with the tilt |

From 2.5 m, 6.5 degrees are 28 cm around the middle of the board, and the board's edge is 25 cm from its middle. The moving picture before step 2 and the small
one beside the rings show this movement, this wide on the board and at this speed; only the distance is drawn shorter than it is. The program holds the same numbers
in one place, `engine/step2_recipe.hpp`: a change here is a change there.

If the page says "less far, but keep it quick", the camera loses the board in fast turning: it goes out of the picture, or it is blurred. A smaller turn at the same
pace helps with both; a slower one is too weak. If the board is lost although all of it is in the picture: press **Stop**, set a shorter exposure in the camera's
driver, and collect again. Turning about one axis after the other also counts, but reaches the limit barely or not at all. Without the push the turning is enough and the distance still does not pass.

### What the signs say

The band at the top of the panel says how things stand. Each kind of state has a sign of its own shape, so it can be told without its colour:

| Sign | Means |
|---|---|
| Plain ring | nothing done yet |
| Ring with three dots | the program is at work |
| Ring that is not closed | NOT ENOUGH YET: go on |
| Ring with a check, **not filled** | ENOUGH: the data is enough. There is no result yet |
| **Filled** disc with a check | a result that passed: "Passed", "Calibrated" |
| Dashed ring with a check | a candidate: its checks passed, its accuracy is not formally accepted |
| Triangle | something else comes first: "Camera first", "Out of date", NOT ENOUGH after Stop |
| Octagon with a cross | it did not pass, could not be done, or its stored files are not as they were saved: "Do not use this result" |

Beside the sentence of **NOT ENOUGH** or **Did not pass** a small still drawing shows what is missing, dashed or hatched in orange: tilt, the corners or a part of
the picture, turning about the IMU's axes or pushing along them, IMU data without gaps, a time that both sensors have in common, the part of the board that is outside the picture. A board with an orange
measure and a question mark: is its size the one in Settings? A bent board with a cross: keep it flat. There is a drawing only where one name says what is
missing; for the rest, and in a window so low that even a smaller drawing would push something out of sight, read the sentence. It does not say how much is missing: that is in the bars. After a result
that did not pass, the second thing to do ("Also: …") has a smaller drawing of its own when there is a name and room for it.
Beside **Camera first** stand the two steps: 1 dashed, it is still open, and 2 with a lock, it waits for step 1.

### Step 1 recorded twice

A camera calibration can pass with a focal length that is wrong ([KI-63](../known-issues.md)). So record step 1 twice. Beside the result the page then shows
this focal length (● on the scale) and the other one (○), with the time it was calculated, and how far apart they are. The grey band is the limit.

- **Orange, with a triangle:** further apart than the limit. At least one of the two is off, and it is not known which. Record step 1 again.
- **Grey:** not further apart. That is **no proof** that they are right: two recordings can share a fault, the same bent board for example.
- **≠:** the pictures have another size, or the lens model is another one. Nothing is subtracted.
- **Nothing there:** no other recording of this camera has passed yet.

The limit is 0.4 % of the focal length, about 10 px for the rig's lens. It is **calculated, not measured**: a focal length that is 0.4 % off puts the camera
0.4 % of its distance to the board off in step 2, about 1 cm from 2.5 m (KI-59). That share is the same for every lens; the pixels are not.

Compared is with the **newest** other result of the same camera that passed and comes from another recording. That need not be the one in use, which can be
old. The same recording calculated again, with other pictures left out, is not counted: it would share every fault. With two different boards the page says so; the
rig's two boards differed by 15 to 25 px, which is not explained. It is advice: it changes neither "Passed" nor what you can press. **Details**, `mscal status`,
`mscal validate` and `mscal collect … --compute` have fx and fy of both.

The blue button is the next step forward that the page advises. While you collect there is none until ENOUGH; then it is **Compute**. **Stop** ends
the collecting and is never blue. "Compute anyway" is never blue, and "Use as a candidate"
has only a blue outline. In a wide window the state and the bars are larger, to be read while you hold the rig.

Beside a result are its numbers with their limits; the black mark on a bar is the limit: at the end of the bar where it has to be full, and
before the end on an error bar, which has to stop short of it. Over the picture: green is covered by pictures, hatched is less sure because no picture reached it, dark was not checked.
The bars of the recording are folded when all of them are met; press the line to open them. *Details* has the checks'
exact words.

**Where the sensors are.** After steps 2 and 3, and whenever their result is in use, the picture area shows where one sensor
sits relative to the other and how it is turned:

![The camera drawn in the IMU's axes](img/15_where_the_sensors_are.jpg)

(The picture is of a made-up mounting, not of a real rig.) The views look at the IMU from three sides, along its own axes as its
data has them, not "front" or "up" of your vehicle. The distances are to scale; the sensors' size is not. The camera is the pyramid, opening the way it looks, with a ▲ at the top of its picture; a LiDAR is a drum
around its z axis. The sentence below says the same in words; *Details* has the numbers. Compare it with a ruler and your eyes:
a camera drawn on the wrong side means something is wrong, whatever the checks say.

- **In colour**: the result passed; "Passed, as a candidate" for a LiDAR.
- **Dashed**: trust the distance less; the note says why.
- **Grey**: the result did not pass or is out of date. It is not a calibration.

**All three.** This button stands beside the steps when two of the three results camera + IMU, LiDAR + IMU and LiDAR + camera are in use.

*With two of them* it says **Two of three** and draws the rig as they give it. What no result holds is dashed: it is worked out from the other two, not measured, and it is as
wrong as they are. *Details* has it in numbers. This is the usual state after steps 2 and 3; nothing is wrong.

*With all three* (LiDAR + camera is not made on this page, but under **Advanced…** or in a terminal) it asks whether the three results fit together: camera + IMU says where the camera is, and LiDAR + IMU with LiDAR + camera says it a second
time, by way of the LiDAR. The page draws the camera twice, in blue where its own result has it and as an orange outline through the LiDAR, and says how far
the two are apart, as an angle and a distance.

- It is a cross-check, not an acceptance. There is no limit, so no sign of good or bad, and it changes nothing about the three results.
- **Small**: the three agree. **Large**: at least one of them is off, and this cannot say which. Under it is what each result says of its own spread; that is
  not its accuracy.
- The gap is drawn to scale and never made larger. One of a few millimetres cannot be seen in the drawing; read the number. Where it is wide enough, a white line joins the
  two places.
- Two errors it does not show in full: one in the camera's own calibration, which two of the results share, can partly cancel; and where the LiDAR's own origin is drops
  out completely.
- The dates are those of the computing, not of the recording. If a sensor was moved between the recordings, the gap contains that too.
- **Not compared**: something is wrong with a result, and the sentence says what: it did not pass, cannot be read, or is of other sensors. Only results in use count;
  a calibration imported from another program does not.

*Details* has the gap along the IMU's axes and the time between LiDAR and camera, worked out from the other two; it holds only if both recordings were timed in the
same way. `mscal status` says the same.

The line under it (**Show the last picture** or **How to collect**) changes the picture area to the usual one, and back. For every
kind of result with two sensors, LiDAR + camera too, the same drawing is under **Advanced… > History > Result**; `mscal status`,
`mscal validate` and `mscal collect … --compute` say the same in words and numbers.

**Review pictures…** (camera) shows which pictures the calibration uses, why others were left out, and what the last
calculation did with each. Leave pictures out or use others, then press **Calculate again**: this makes a new calculation;
the recording and the earlier result stay. It also works later, for the result in use.

**Save result…** writes the result in use to a folder. **Settings…** has the board, the topics and, instead of live
sensors, a recording. **Advanced…** has everything else (LiDAR + camera, IMU noise, all runs; [getting-started.md](getting-started.md)).

| It says | What it means |
|---|---|
| Live sensors are off | The owner has not allowed mscal to listen on this computer; the page shows the command |
| Nothing arrives on … | The sensor's driver is not running, or runs on another ROS domain (Settings) |
| no board with 6 × 9 inner corners | mscal looks for the board in **Settings…**, and this is its count, rows first as there. Is it the one in your hands, and is all of it in the picture? Once the board is found regularly it says only "no board" |
| The board is not recognised | The board in Settings is not the one in view |
| only part of the board | Step 2, AprilGrid: less than two thirds of its tags are in the picture. The rest is beyond the orange edge: point the camera there, make the turns smaller, or step back |
| too near: step back | Step 2: beside the board the picture has no room for the circle. Step back until the board is no larger than the four orange corners. It is a sign, not a check. It does not come where mscal does not know the board's size (several checkerboards) |
| only part of the board read | Step 2, AprilGrid: enough of it is in the picture, but less than two thirds of its tags could be read. Blur does that: shorten the exposure, or turn less far at the same pace |
| Board search: black squares separated … | How the AprilGrid was searched for this result, and whether you stated it or the program decided. Two results of one board are comparable only if it is the same. To state it: **Settings…**, "Small black squares" |
| NOT ENOUGH | The bars show what is missing. **Compute anyway** is possible; the result's checks decide. After Stop nothing is calculated by itself from such a recording |
| The camera and the IMU do not show the same motion | Is each of them fixed to this rig? Are the right camera and the right IMU chosen in **Settings…**? Then collect again |
| The board's motion and the IMU's agree too little, or only partly so far | A board partly out of the picture spoils the result. Keep the whole board in the picture all the time: turn less far, or step back |
| The camera (or the IMU) was timed by arrival …, and the board's motion and the IMU's agree too little | That sensor's own clock jumped or stood still, so the program had to use the time its data arrived, which is less exact. Collect again; if it comes back, look at the sensor's driver |
| Tilt the board differently here … | The board reaches the corner, but this picture is too like an earlier one to be taken. Tilt it another way or change the distance, then hold still |
| Bring the board into the … corner once more, tilted another way | The corners are far enough out, but this one was seen in one visit only. Come back to it later with another tilt: a second visit makes the result safer. With ENOUGH it is a recommendation, not a condition |
| Corners: … px, 1 of 2 visits | The board was far enough out, but in one visit only. Before ENOUGH it has to be there in two: come back to the corner after a few seconds elsewhere, or go to another corner |
| Checked by an older program. It stays in use … | The result was checked by an earlier version of this program, whose checks were a little different. It stays valid and in use, and nothing has to be done. To apply the newer checks, validate it again under **Advanced…**, or collect again. If it does not pass them, it still stays in use until you replace it |
| Further into the … corner, by about … % … | The board is in the right corner but not far enough out, and this picture is too like an earlier one to be taken. Move it on by that much of the picture's width and tilt it another way |
| Nearly there: hold on … | The newest pictures are being checked: well under a second on a fast PC in a test recording; not measured on the Jetson yet. It can take some seconds, more with many pictures, when the pictures fit the board badly (a bent board, blurred pictures). You need not wait for it: after **Stop** the whole recording is checked, and that check decides |
| The IMU's own timestamps stand still | The IMU has no satellite time. The rotation can be found; the time offset will be inexact |
| Pictures are being lost between the camera and mscal | It is happening now: at least 3 % of the pictures of the last 10 seconds are missing, told by the camera's own time stamps. The computer is too busy to take every picture in. Close other programs, above all those that show or record the same camera |
| … were lost between the camera (or the LiDAR, or the IMU's driver) and mscal | So many of the whole recording never arrived. A few do little harm; with many, close other programs and collect again |
| The recording stopped early | The connection to a sensor ended by itself; what came before it is judged |
| The pictures have gaps | Data is missing in the middle: collect again if the result does not pass |
| Timed: camera by its own clock, IMU by arrival … | Beside a camera + IMU result: which clock said when each picture and sample was made. The stamps of the sensor or its ROS driver are more even than the arrival at the computer. In brackets is why it could not be used |
| IMU data is missing | The sentence says how much and the longest gap. Samples that only arrived late are not counted, as long as the IMU's own clock runs. A few missing samples do little harm; if the result does not pass, check the IMU's cable and driver |
| The IMU's data keeps breaking off | The IMU's data has gaps so often that too little of the motion is left to calculate with. Stop, check the cable and driver, close other programs, collect again |
| … pictures could not be written in time | The disk or computer was too slow for every picture. It does no harm to the camera step if the result passes |
| Not finished | A collection was cut off, or mscal was closed before its check. **Check it** uses what is there; **Leave it** stops the question, the files stay |
| About the distance between camera and IMU … | Gaps in the IMU data left little unbroken motion to find that distance with: trust it less, or collect again |
| The disk is almost full | The recording ends by itself before the disk is full. Delete old folders in `recordings` that no result needs, or stop earlier |
| Keep turning until you press Stop … | The rig stands still. The turning is an average, so standing still lowers it |
| Turn … less far, but keep it quick | Many pictures in fast turning do not show the board: it went out of the picture, or it was blurred. Turn less far, there and back in a little over a second. If the board is lost although all of it is in the picture: press **Stop**, set a shorter exposure in the camera's driver, and collect again |
| Stop here and calibrate the camera first | Step 2 needs the camera's calibration to count the turning. Do step 1, then collect again |
| While collecting it looked like enough … | The recording is checked as a whole after Stop, and that check decides: collect again a little longer, as the page says |
| Choose a recording | LiDAR + IMU cannot listen to live sensors yet: choose a recording in Settings |
| Passed, as a candidate | A LiDAR + IMU result passed its checks; its accuracy is not formally accepted |
| Which sensor? | This folder has several cameras or IMUs; use a folder of its own for each |
| Did not pass | What to do differently; ✗ marks the numbers that missed their limit |

"Enough" is a prediction from the same limits the result is checked against later. For the camera step, and for the turning in step 2, the page asks for a
little more than the limits while collecting, so that ENOUGH still holds after Stop. Only the result's own checks decide.
The same in a terminal: `mscal collect camera --ros2 --target board.yaml --compute`, and for LiDAR + IMU
`mscal collect lidar-imu --replay FOLDER --compute` (no board). `--compute` calculates only when the recording is enough;
`--compute-anyway` does in any case. With `--check FOLDER` instead of `--ros2`
it judges a recording made before. If that recording was cut off, its files are repaired first: entries that are not complete
are removed, and the program says how many. If you want to keep the original as it is, check a copy.
