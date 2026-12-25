# ADR-0008: One simple page to collect, judge and compute; live data from the running ROS 2 drivers

**Status:** Accepted (owner, 2026-12-16)
**Deciders:** Product/project owner (the page, the live source, which calibration first), engineering (details)

## Context

The first use of the GUI on the rig's Jetson showed that it is too hard to use. The owner: "I just want to run and
collect data and know the data is sufficient or not to compute"; most other functions could be on another page.
Until now the GUI worked only on recordings made and converted elsewhere, and the review windows judged them
afterwards, when the rig was already put away.

On the rig, the sensors are held by ROS 2 drivers (`/basler/image_raw`, `/openrtk330/imu/data_raw`). A native SDK
adapter cannot open the camera while its driver runs.

## Decision

1. **One page first** (`apps/gui/simple_page.cpp`): choose Camera or Camera + IMU, *Start collecting*, see the picture,
   ENOUGH / NOT ENOUGH, what is missing and the one thing to do now, *Compute*, passed or not, *Use this result*. All
   previous pages are unchanged behind **Advanced**.
2. **Live data from ROS 2 topics** (owner's choice; reverses "native SDKs for live sensors" of ADR-0007 for this
   use). `devices/ros2_device` only listens: no publisher, no service call, no parameter, no driver setting. Choosing
   it authorised read-only listening to those two topics on the rig, nothing else.
3. **The gates of ADR-0007 stay in front of it**: build option `MSCAL_WITH_ROS2` (default OFF; on in the Jetson
   package) and the machine's policy file, which only the owner creates. The page shows the command and never runs it.
4. **Camera + IMU is first**, with the camera step it needs.

## How

- `engine::Collector` looks on while `engine::record` records (`RecordObserver`) and feeds the same capture sessions as the review windows
  (`CaptureSession::live`, `CameraImuCaptureSession::live`). After Stop the recording is imported and judged again from
  its files; only that verdict lets a task be made. Calibration still reads recordings only (ADR-0007 §1).
- How an AprilGrid is printed (border, separated corners) is guessed live from one picture, then decided by pictures from
  the whole collection, one every half second (see "Steady while collecting"): only the prints that can still be the
  answer are counted, and at most 128 MiB of accepted pictures are kept to be searched again. What decides is how well the
  corners fit a flat board (2026-12-22, KI-17, `docs/evidence/aprilgrid_print.md`); what the user stated is not decided. The check of the recording is given
  the board as the user stated it and decides from a sample of its own, as every run does.
- What is missing is said (2026-12-17): pictures and IMU samples the middleware lost (`lost_transport`); pictures and scans missing in the
  device's own stamps (`missing_by_stamps`, 2026-12-25, KI-54), and while collecting that pictures are being lost now; a listener that
  ended by itself (recording state `stopped`), gaps in the pictures, samples that are not numbers. Missing IMU data is
  the reader's own sentence (`StreamTiming::loss_note`): samples that arrive late are not missing. What was lost is read
  from the device's own stamps (`device_stamps.csv`) when its clock runs, at the host's pace and without a step; otherwise
  from the receive times, as before (2026-12-22). The gaps that decide stay those of the times the calibration uses.
- Which times those are (2026-12-22): camera + IMU times each stream by its own clock when that runs (`docs/timing.md`), in the check after Stop
  as in the run, and the result says which. While collecting, the page counts by arrival: a line through a clock needs some of
  the recording first. That can say more turning than the run then finds (rig, 2026-12-22, the run both ways: 0.114 by arrival,
  0.107 rad/s by the stamps); the margin below covers it, and the check after Stop decides.
- Camera + IMU counts turning as the run does (2026-12-22): pairs of neighbouring pictures with a pose that agree with the gyro,
  by the run's own functions. While collecting it is a sample, given less two standard errors and at least 15 % (`kLiveErrors`,
  `kLiveLeast`); after Stop every picture is looked at and the number is the run's, which takes about as long as finding the board
  does in the run. Without usable intrinsics there are no poses and never ENOUGH. Evidence: `docs/evidence/camera_imu_live.md`.
- Turning is not enough when the pictures do not follow the IMU (2026-12-22, KI-19): once it is enough, the correlation of the turning speeds
  is judged too, from 0.5 while collecting (`kBelongTogether`: by arrival times the number is lower than the run's) and with the run's own limit after Stop. Below 0.8
  ENOUGH carries a note while collecting (`kAgreeWell`). The bar is there only when it fails, as for IMU gaps.
- The turning is a mean, so standing still lowers it: the page then says to keep turning until Stop. When fast turning loses the board, the
  advice is "more slowly, and for longer", never "faster". Since 2026-12-25 it is "less far, but keep it quick": slower is too weak, and longer cures nothing
  ([turning_words.md](../evidence/turning_words.md)).
- One loss changes ENOUGH: motion across an IMU gap does not count, and at least the share of the motion that the check
  `imu_support` asks for has to be without one. The page counts with the check's own `PairSupport`, but over the frame
  interval around each picture it looked at, so near the limit the run can decide otherwise.
- That share does not cover the lever arm, which needs two of its windows in a row (1 s) without a gap: EuRoC `imu_april`
  with 80 ms cut out every 600 ms keeps most frame pairs, and its run fails. So at least 20 of the pictures looked at
  must also follow such a stretch, as the run needs 20.
- "Enough" follows the validator's checks, not the ROS position bars. For the intrinsics a trial calibration of the
  pictures taken so far gives tilt, fit and principal point (`TrialFit`); the position bars advise and do not decide.
  It is a prediction: the validation of the run decides, and adopting stays an explicit step.
- Every picture and IMU sample is written, for both calibrations (2026-12-17, owner; before, the intrinsics wrote only
  the pictures they took). After Stop the pictures of the intrinsics are chosen from the recording, so the choice no
  longer depends on how fast the computer was. At 1920x1200 and 20 Hz this is about 2 GB a minute: the page shows the
  free space, warns when the disk will be full within two minutes, and the recording ends by itself before it is.
- The check looks at 600 pictures spread over the recording, at least two a second. Looking at more finds a few more
  places and takes longer. It is a fixed number: searching on until it is enough would pass a recording at the limit by
  luck. The check decides, also where the live view said ENOUGH; the page then says so.
- Large live pictures (from 1400 px width) are searched at half size and their corners refined at full size, so that
  the page keeps up on the Jetson. The check of the recording and the run search at full size, as before.
- The listener subscribes as rosbag2 does: reliable when every publisher offers it, else best effort (2026-12-17; before,
  always best effort, which lost pieces of large pictures). The rig's recordings of 2026-12 list both drivers as reliable.
  A listener that hangs does not hold back a driver with a limited history, but can delay one that keeps everything. Which
  the rig's drivers do is not in the recordings: to be looked at in an authorised session (`ros2 topic info -v`).
- The listener is a Python script, one process per topic, that passes serialised messages through a pipe. mscal does
  not link ROS: one package runs with and without it, and a driver's message rate never depends on the GUI.
- `mscal collect` is the same in text (`--ros2`, `--replay`, `--mock`).
- A collection that was cut off (its manifest says so) or closed before its check is found in `recordings/` when the page
  opens, and offered. *Check it* recovers it if needed (`devices::recover_recording`) and judges it as after Stop
  (`Collector::judge`, `mscal collect --check`), with the board that is in Settings now. *Leave it*, and a collection that
  turned out not to be usable, are remembered in the workspace's settings (`collect_left`); no file is deleted.
- `lever_arm_support` is Advisory and decides nothing, but below its limit the page and `mscal collect` show its reason with
  a camera-IMU result (owner, 2026-12-17: less than half lost is not enough by itself).
- The page's choices are in the workspace's settings under `collect`; no workspace record schema changed. The recording's
  manifest did (`mscal.capture/4`, then `/5`, `docs/devices.md`).

## Steady while collecting

2026-12-22. ENOUGH came and went at the limit, and could be said of data that the check after Stop then refused. The causes,
each reproduced:

1. The reach needed is measured from the principal point, which moves with every trial fit (rig: 946 to 965 px with the
   board's reach unchanged).
2. The reach rests on two pictures. After Stop other pictures are chosen and other ones held out, so one of them can go.
3. The live view could search for another print of the AprilGrid than the check. The first 20 pictures of `cam_april` say
   "separated corners", the whole recording does not: 44 pictures live where the recording gave 13.
4. A picture that the run drops as an outlier still counted for reach and area.
5. The current pictures were judged with an older trial fit.
6. Compute pressed while collecting went on to calculate after Stop whatever the check said.

What follows from them (`judge_intrinsics_live`; the validator and its limits did not change for it):

- ENOUGH is *entered* with a margin (`kLiveMargin`): 5 pictures more than the limit, tilt x 1.2, area x 1.1, error x 0.95, and
  the reach met by the third-farthest picture with 0.05 of a grid cell to spare; also by the pictures that are in the trial
  fit already, and with the print decided. It *stays* as long as the limits themselves are met.
- Each corner twice (2026-12-22, KI-15): once the corners are far enough out, the page asks for the corner visited least, "once more,
  tilted another way", until each has had two visits. A visit ends when the board has not been seen that far out there for 2 s; of
  several corners the one visited longest ago is named, so that it is not the one the board is in. It is advice: while more
  pictures are needed anyway it is the sentence, with ENOUGH a note, and it never takes ENOUGH back. Tilt and a corner not reached
  come first. If all of the reach is one single visit, it comes before the advice on left/right, up/down and near.
- Two visits before ENOUGH (2026-12-22, KI-15): the calibration pictures that reach far enough must come from two visits, to one corner
  or to two. Pictures with a visit to a corner in common are one, however they are tilted. Else the bar "Corners" says "1 of 2 visits" and
  the sentence asks for the other one. Like the rest of the margin it is asked for before ENOUGH is said, not after, and not after
  Stop: then the check decides, which knows holds of the board (validator 1.3), not visits. `docs/evidence/corner_reach.md`.
- The bars, the circles and the sentence show the limit that applies, so they never say "met" beside NOT ENOUGH.
- The recording after Stop is judged by the plain limits, without the margin. Dropped pictures do not count in either.
- When the answer about the print changes, the accepted pictures are searched again; those without the board then are given up.
- After Stop, a recording that is not enough is not calculated by itself. The page says so and offers *Compute anyway*;
  `mscal collect --compute` stops with exit code 3, and `--compute-anyway` goes on.

The margin was chosen by simulating live sessions over two recordings (six each) and is a compromise: larger ones (0.1 of a
cell, 25 or 30 pictures) were as often right and said ENOUGH later or not at all. It makes a refusal after ENOUGH unlikely, not
impossible. Camera + IMU has a margin of its own on the turning (see "How"); LiDAR + IMU has none. The sentence and the stop before calculating apply to them too.

## Which pictures a calibration uses

Owner, 2026-12-17: keep every recorded picture, calibrate with the chosen ones only, keep the choice, and let it be
reviewed and changed later. The choice belongs to the task, so no recording and no sealed run is ever edited:

- `settings["frames"]` is what the run uses, and the authority. `settings["selection"]` tells how it came about; the
  algorithm does not read it, and the run seals it with the other settings (no record schema changed).
- `selection`: `version` 1; `chosen_by` `program` or `user` (anything decided by hand); `program` (mscal's version);
  `rule` (`id` and its numbers); `based_on`, the task it was made from; and `frames`, for each path a `status`
  (`used`, `rejected`, `no_board`) and, where there is one, a `reason` (`duplicate`, `moving`, `by_hand`). A picture
  that is not listed was not searched. The frames that are `used` are exactly `settings["frames"]`.
- Outliers are not in it: the run finds them itself, and dropping them beforehand would move the limit it finds them by.
- `CaptureSession::choose` picks from a recording, in order of time, what shows the board, is new and is held still. The
  result depends on the recording and the rule, not on the computer's speed. Pictures too far apart in time to tell
  movement from a new place (0.5 s) are not refused for it.
- `CaptureSession::open_task` opens the choice of a task again. A changed choice is a new task. If `frames` was edited
  without the list, `frames` counts and the next list is written from it.
- *Review pictures…* on the page, and *Capture frames…* of a saved task under Advanced, show the choice in the capture
  window and beside it what the newest run did with each picture (in the result, kept aside to check it, dropped as an
  outlier; from the run's own `selection`): used does not mean that it is in the result.

## What the page draws

Owner, 2026-12-18: the simple page is the GUI, and a picture is understood faster than text ([direction.md](../direction.md)).
The engine measures and the page draws; `mscal collect` says the same in text.

- **Camera, collecting** (`CollectVerdict::map`). Over the live picture: the cells in which no picture showed the board yet
  are hatched, two circles show how far two pictures reach and how far they have to, and an arrow goes to the place the
  sentence speaks of. The cells are the 8 x 6 that `coverage_fraction` counts (`coverage_cells`, one function for the check and
  the drawing). The circle to reach is the area of use less one cell, because `radial_coverage` passes there; drawn at the
  area itself, the bar would be full with the circle not yet reached. No arrow when the sentence is about tilt or distance.
- The covered area decides, and now has its bar, *Area* (before, it decided without being shown).
- **The result** (`collect_result`). Numbers against their limits in plain words ("Turning speed 0.08, needs 0.20 rad/s");
  an error is a bar with its limit marked. Checks that did not pass, and a few numbers that always say how good the result is;
  the checks' own sentences are under *Details*. A number that failed is never rounded onto its limit. The bars of the
  recording stay beside it under a title of their own, because the two can differ near a limit.
- What the result measures again (tilt, corners, area, number of pictures) is shown once, as the result has it
  (`CollectBar::same_as`). The recording's bars are folded when everything left in them is met (core session's review,
  2026-12-18), and the number of pictures of the result is shown only when it failed: "Pictures taken 20 of 15" beside
  "Pictures used, needs 10" read as two limits for one thing. What was seen in the newest picture ("board found") is said
  below it, not over its top left corner, where a missing place often is.
- **Camera + IMU, collecting** (`CollectVerdict::turns`). Under the picture, never over it (the board has to stay in view),
  the IMU's three axes, each with a ring in the plane it turns in: the ring is filled as far as the bar *Turn about x/y/z*
  (the same `progress`, so a full ring is a met bar), green when met. The axis the sentence asks for is the only strong
  orange: thicker, with ⟲⟳, and the words beside it say the same ("turn back and forth about y", or "one axis at a time"
  when every axis is fast enough only together); other axes not yet met are a pale orange (core session's review,
  2026-12-18). The axes are the IMU's, not the camera's: its frame is what the check measures.
  At the right end a small moving camera shows what the asked-for turn is on the rig (`TurnPicture`, 2026-12-22, the owner's choice): nod, left and
  right, or sideways tilt, one arrow, the name and the IMU's axis; the sentence says the same. The engine names it (`CollectTurns::turn`) from the
  rotation between IMU and camera that the count finds anyway, only when it is sure enough (known to 5 deg, 50 pairs, two axes turned about, the camera
  upright; rules and replays in `docs/evidence/camera_imu_live.md`). Otherwise there are the rings alone, as with LiDAR + IMU and after Stop. If the
  estimate changes, the name changes with it; if it becomes less sure than 10 deg the picture goes. It decides nothing. It is a widget of its own:
  only its own place is painted again, 12 times a second, and only while it is seen.
  No drawing before the camera has seen anything, none on the camera step, and none once Compute is
  pressed: a result gives its own advice, which can differ from the recording's.
- **LiDAR + IMU, collecting** (2026-12-18; owner: a candidate step, after the drawn screens). The newest scan from above
  (480 x 480, the scale from the 90th percentile of its ranges, a cross at the LiDAR), and under it the same turning guide
  on the IMU's axes. The bars are what the recording's own review measures (`LidarImuCaptureSession::live` gives the
  numbers of `open().status(last)`, tested): turns per axis, each turn on its own, change of speed, scans. Whether the LiDAR
  can follow its scans shows only after Compute, and the page says so. From a recording only: LiDAR from live sensors
  needs a PointCloud2 listener in `src/devices`, which is the owner's to allow. It does not wait for the camera step.
- **A candidate is never shown as final** (direction.md, rule 8). A LiDAR + IMU result that passes is "Passed, as a
  candidate", in amber, with the engine's `kCheckedNotAccepted` and the algorithm's caution; the button is "Use as a
  candidate", the adoption dialog shows the caution, the step reads "✓ candidate" and, in use, "Candidate in use" with
  `describe_slot`'s label. Never "Calibrated". `mscal collect lidar-imu` says the same.
- On a camera result, circles from the validation's `area_of_use`: covered by pictures, less sure (the lens model continues
  there without pictures), not checked. No error for each place: there are too few corners in one to say it honestly.

### How it looks (2026-12-22)

The owner found the functions and their places enough, but the page "too plain" and not well aligned, and chose one of three drawn directions: panels.

- **One place**: `apps/gui/look.cpp` has the colours, the type, the style sheet, the sign beside the headline and the panel. A page says what
  something *is* (`Tone`, the role of a button), never which colour. `test_gui_look` walks through the page's states and checks that each headline
  has its own sign, that only "Passed" and "Calibrated" have the filled one, that at most one button is marked as the next step and only while
  it can be pressed, and that no word is cut off.
- **The same on every desktop**: widget style, palette, font and size are set by the program, not taken from the desktop's theme; only a larger type
  is followed. Ubuntu is used where it is installed (the PC and the rig's Jetson have it), and no width depends on it.
- **Read from two metres**: where the panel has 620 px or more, the headline is 3 times the basic type, the bars and their words 1.4 times. A
  sentence of more than 100 letters in the band is set in 0.8 of the size of a short one, so that the band does not grow with it. By its length,
  not by its lines, so that the size does not jump with the window.
- The columns of the bars follow the room there is, down to the smallest window (1016 x 451); there a long value takes a second line.
- The panel ends where its text ends, so that a page with little to say has no large empty box.
- Signs that carry the state are painted, as no font has all of them alike. No animation, no blur.

## Consequences

- Host receive time includes the driver's and the middleware's delay, and its jitter. The IMU driver's header stamps
  stood still on 2026-12-16 (no GNSS time): the page warns, and a camera-IMU time offset from such a recording is
  inexact (`docs/timing.md`). On the rig's Jetson (2026-12-16, 10 s, listener alone) the camera arrived at 20.0 Hz with
  gaps of at most 62 ms, the IMU at 100.0 Hz but in bursts: median gap 15 ms, at most 20 ms, instead of 10 ms.
- The camera's automatic exposure is not changed by mscal; the page advises a short, fixed exposure for camera-IMU.

## Evidence

| What | Type | Result |
|---|---|---|
| EuRoC `cam_april`, `imu_april` played in real time through `mscal collect --compute`, 3 times (2026-12-17) | recorded data | ENOUGH; validation passed, both, every time; cx 364.6. Corrects the first version of this row: until `b9cb70d` the guess from one live picture decided the calibration (cx 373.8), and `imu_april` could fail with it (found in review) |
| EuRoC `imu_april` with 80 ms of IMU data cut out every 200, 600, 1300 and 2000 ms, replayed (2026-12-17) | recorded data, damaged | 200 and 600: NOT ENOUGH, and the run fails; 1300 and 2000: ENOUGH, validation passed |
| Rig recording of 2026-12-16, camera and IMU (all samples there, late in bursts) | recorded data | no warning about missing data (before: "23 gaps"); NOT ENOUGH, validation failed, as before |
| Losses with ROS 2 Humble, 1920x1200 at 20 Hz from a fake driver on the PC | synthetic, real middleware | of 600 sent, 513 received and 86 reported lost; before, no loss was reported |
| The same, listening as the driver sends, 600 sent each, PC busy (2026-12-17) | synthetic, real middleware | driver reliable: 600 received; best effort: 559, 40 reported lost. Listener frozen for 12 s: the pictures of that time are lost and all but 1 to 5 of them counted, and the driver kept its 20 Hz (longest publish call 14 ms). Not tested with the rig's drivers |
| Reliable listener frozen for 12 of 24 s, by the history the driver keeps (2026-12-17) | synthetic, real middleware | last 1 or 5 pictures: 480 of 480 published, longest call 25 ms; everything (`KEEP_ALL`, 1000): 480 of 480, but two calls over 30 ms, the longest 170 ms; 20 ms with a best-effort listener |
| EuRoC `cam_april` twice and three rig recordings, replayed with every picture kept and the choice after Stop (2026-12-17) | recorded data | `cam_april`: 31 pictures chosen both times, ENOUGH, passed (before: 17 to 35, as the computer was busy). Rig: 38, 49 and 31 chosen, NOT ENOUGH and failed, all three; the recording of 2026-12-11 that had failed on tilt alone now also fails on `rms_px` (1.03 of 1.0) |
| The same four recordings, looking at 150, 300, 600, 1200 and all pictures (2026-12-17) | recorded data | the same verdict for three; the rig's of 2026-12-16 is at the limit (tilt 3.4 to 6.0° of 5) and ENOUGH only with all. 600 takes 3 to 19 s on the PC; not measured on the Jetson |
| Rig recordings of 2026-12-11 (2) and 2026-12-16 (1), camera | recorded data | NOT ENOUGH; validation failed, all three, on the checks named before |
| Listener with ROS 2 Humble and a fake driver (1920x1200 Bayer 20 Hz, IMU 100 Hz) | synthetic, real middleware | received and read correctly |
| Listener on the rig's Jetson with the running drivers, 10 s each topic | real hardware, listening only | camera 20.0 Hz, IMU 100.0 Hz, drivers kept running |
| Half-size against full search, 37 + 40 + 40 rig pictures | recorded data | board found in 33 / 23 / 39 against 30 / 18 / 36; 3 to 4 times faster on the PC |
| `mscal collect camera --replay` on the rig's Jetson, 12 s of a rig recording at 20 Hz beside the running drivers | real computer, recorded data | about 5 searches per second, 1.4 cores, no dropped sample reported |
| The page's complete flows (`test_gui_simple`) | synthetic, real widgets | passed |
| Three rig recordings and EuRoC `cam_april` played through the page with the map and the new result (2026-12-18) | recorded data | verdicts as before: the rig's three NOT ENOUGH and failed, EuRoC ENOUGH and passed; the pictures were looked at. Nobody has used it on the rig yet |
| EuRoC `cam_april` in real time, stopped at the first ENOUGH or 5 s later, PC idle (4) and busy (3; 14 cores kept at work) (2026-12-22) | recorded data | ENOUGH at 57 to 67 s; the check of the recording agreed and the validation passed, 7 of 7. With the print decided by the first 8 pictures: ENOUGH at 36 and 44 s, refused both times |
| `cam_april` beside the test suite and a build, while ENOUGH still waited for the pause after each trial fit, 3 times (2026-12-22) | recorded data | 2 of 3 reached their end (72 s) without ENOUGH, though the recording was enough and passed; hence no pause then. Not repeated under the same load: the row above had another |
| `cam_checkerboard` (EuRoC), which was not used to choose the margin, stopped at ENOUGH, 3 times (2026-12-22) | recorded data | ENOUGH at 47 s, agreed, passed, 3 of 3 |
| Rig recording of 2026-12-11 at 19:16 to its end, 3 times: before, and twice after (2026-12-22) | recorded data | never ENOUGH while collecting; NOT ENOUGH after Stop (930 of 948 px). Before, it was calculated anyway and failed; now it is not calculated |
| Six simulated live sessions each over the stored corners of three recordings, stopped at ENOUGH, 2, 5 and 10 s later (2026-12-22) | recorded data, simulated timing | refused after Stop, before: `cam_april` 3, 1, 1, 0 of 6, `cam_checkerboard` 3, 2, 0, 0, the rig's 1 of the 1 that said ENOUGH; with the margin 0 for the first two, and the rig's never said ENOUGH. Another rig recording never did under any rule; a third was not simulated. ENOUGH comes later: median 61 instead of 53 s, and 64 instead of 39 s |
| What it costs to decide the print while collecting: the first 70 s in real time, print not stated against stated, twice each (2026-12-22) | recorded data, PC only | The rig's AprilGrid (1920x1200, recording of 2026-12-11 at 19:24): 1.34 to 1.40 cores against 1.23 to 1.32, 11 to 12 pictures searched a second in both, at most 332 MiB against 154. EuRoC `cam_april`: 1.09 cores against 0.79, 19.6 pictures a second against 20.0, at most 322 MiB against 123; the counting itself is about 3 % (1.5 s in 72 s), most of the rest are trial fits of a few more pictures. Counting all four prints each time: 1.63 to 1.72 and 1.39 cores, and 17 pictures a second. Not measured on the Jetson |
| Which prints are counted, simulated 300 times over the stored counts of four AprilGrid recordings (2026-12-22) | recorded data, simulated timing | only the two that can still be the answer, every 0.5 s: as often right as all four, with 28 to 40 % of the searches. Less often (an interval growing with the collection): wrong at the end in 33 to 58 of 200 on the rig's board, where the two answers are close (1.7 of 2) |
| `coverage_fraction` before and after the cells got their own function, 500 random sets of corners, also on and beyond the image edge | synthetic | equal |
| EuRoC `imu_april` and the rig's camera-IMU recording of 2026-12-16 played through the page with the turning guide (2026-12-18) | recorded data | EuRoC: every ring full and green, ENOUGH, passed; rig: every ring short, z then y asked for as in the sentence, NOT ENOUGH and failed, as before; no guide on either result. All eight pictures were looked at |
| A synthetic 30 s LiDAR + IMU recording (32 beams) through the page, replayed with simulated arrival times (`test_gui_simple`, 2026-12-18) | synthetic, real widgets | ENOUGH; passed as a candidate; used as a candidate, with the caution shown; "Candidate in use", also with live sensors set; never "Calibrated". About 50 s, 273 s with ASan |
| Hilti 2021 `uzh_run2`, 10 to 60 s (`lidar0`, `imu0`), played in real time through the page (2026-12-18) | recorded data (public) | NOT ENOUGH: turns about x 0.18 of 0.20 rad/s, and x asked for; Compute anyway: did not pass (turning 0.17 of 0.20, distance error 5.2 to 5.4 % of 3 % over three replays, known issue KI-4), as the Hilti test expects. The pictures were looked at; a long value on a result wraps instead of reaching under the scroll bar. Nobody has used this step on the rig |
| The legend's boxes beside a badge of every colour, collecting and result (`CollectViewLegend`, 2026-12-22) | synthetic, real widget | each box has its own colour; before, each was filled with the badge's |
| The first 25 s of the rig's `intrinsics_191628` played through the page (2026-12-22) | recorded data | eight pictures looked at, badges "board found" and "no board": the box "board not shown here yet" grey and hatched in all |
| Share done of the LiDAR odometry with 3 passes, 1 pass and without de-skew (`OdometryProgressCountsEveryPass`, 2026-12-22) | synthetic | rises to exactly 1; before, 2.86 with 3 passes |
| Hilti 2021 `uzh_run2`, 10 to 60 s, computed through the page (2026-12-22) | recorded data (public) | 0 to 99 % without a step back, then the last steps in words; before, 266 % was seen. Did not pass, as before |
| The check after Stop with `MSCAL_CHECK_THREADS` 4, 6 and 8, which raised both the search and the decision how the board is printed; recording 3 of 2026-12-22 (120 s, camera + IMU), both drivers running, nice 10 (2026-12-23) | real Jetson, recorded data | 125, 89 and 76 s (4922a9b: 148 s); the same verdict and numbers in all 8 runs. Memory at most 0.90, 1.28 and 1.64 GB, hottest zone at most 50.5, 51.6 and 52.1 °C, at least 11 GB free |

**Open: how many threads the check after Stop uses.** The search: all cores but two, at most 8 (6 on the rig's Jetson). The decision how the board is printed: half of them, at most 4. A
candidate until the next version's rig check, which measures it.

- This default was not measured on the Jetson. Expected: slightly above the 89 s with 6, and about 0.9 GB (estimated from memory samples every 2 s, not measured).
- It also reaches the camera's own step and the searches of the Advanced window (`CaptureSession::preload`). Neither was run on the Jetson with more threads.
- Not tested either: whether the page stays smooth meanwhile, the drivers' data rates, normal priority, longer recordings.
- `MSCAL_CHECK_THREADS=N` (1 to 64) sets both numbers. It is for tests, not for users.
- Most of the memory is the tag detectors' tables, 36.5 MB each, one for each of the 4 prints in each thread. The threads could share them; left out, as it would save memory only in the first seconds.

**Open: camera + IMU timed by the sensors' own stamps while collecting (KI-21).** For the next version's rig check:

- The time of the count, once a second, on the Jetson: not measured. It grows with the length of the recording: on the PC 38 ms after 120 s and up to 87 ms after 306 s (with other
  work beside it), when every picture is looked at. To look at: a long recording, and whether pictures are left out or the page stutters towards its end.
- ENOUGH on the sensors' own stamps has not been seen with a real recording: the rig's three turn too little for it. To look at: a recording that turns enough, what Details says times
  each stream, whether ENOUGH comes and stays, and whether the check after Stop agrees.

**Not done yet:** a recording from the live sensors through mscal (it needs the owner's policy file and somebody to move
the board), and any camera-IMU result from the rig.
