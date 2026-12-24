# Release notes

## 0.2.0~rc1 — candidate, cut on 2026-12-24

The first candidate of 0.2.0. It follows 0.1.0 (commit 4922a9b), which is on the rig's Jetson since 2026-12-23. `mscal --version` and Help > About say
`0.2.0~rc1` and the commit. "KI-" numbers are the entries of [known-issues.md](known-issues.md).

**Nothing of this version has run on the real Jetson yet.** What is not known because of that: "Not checked" below.

### New

- **Pictures instead of sentences.** The page shows what to do in moving pictures: how to hold and move the board, how to turn and push the rig, what is missing,
  which clock failed. The sentence stays under Details. In a low window a picture is smaller, or the sentence stands there instead.
- **Camera + IMU: the sensors' own time stamps count while collecting too** (KI-21), as they do in the calculation. Before, the page counted by the time the data
  arrived, and showed less than the result had. A sensor whose clock stands still or jumps is timed by arrival, and the page says so.
- **A warning when the calibration board seems bent** by more than 3 mm (KI-23). It never fails a result, and no warning does not mean that the board is flat.
- **"Nearly there" is shorter** (KI-16): the trial fit while collecting took up to 15 s with 55 pictures on the PC and now takes about 0.25 s. The check after Stop is as thorough as before.
- **A second camera + IMU method, "turning from the gyro"** (`camera_imu.gyro_attitude`), a candidate. Under Advanced and on the command line it can be chosen by name. The
  method used without choosing is the same as in 0.1.0.
- **AprilGrid tags at the edge of the picture can be left out** (KI-35), a setting that is **off**: `edgeMarginPx: 4` in the board file.
- Times are shown in the computer's local time, and the programs and the package name the commit they were built from.

### Corrected

- KI-18: AprilGrid corners were off by half a pixel, which moved the principal point by 0.5 px. **A camera calibration made with an AprilGrid by 0.1.0 should be made
  again**; the page says so where it matters. Checkerboard results are not affected.
- KI-24: a picture that OpenCV refuses ended the program. Now the file is named.
- KI-25: a long recording name squeezed the bars while computing.
- KI-27: the limits of one task could judge the adopted result of another.
- KI-28: a replay did not hand on the time stamps a recording was made with.
- KI-29: step 2 could be started when it could not succeed. Now the page says "Camera first".
- KI-32: a stored result that is not valid any more was not always spoken of first.
- KI-41: one picture whose corners all lie on one line could stop a camera + IMU calculation. Such a picture is left out, and the run says so.
- After every status the panel was one line too high for a moment, or for longer on a slow computer.

New versions of the methods: camera_intrinsics 1.4.0 (its check 1.6.0), camera_imu_rotation 1.6.1, camera_imu.accel_lever_arm 1.7.1, lidar_camera 1.8.1; new:
camera_imu.gyro_attitude 1.2.1. Results stay as they were calculated. With a result in use that was checked by an older version, the program notes it and advises
to run the task again.

### Known issues that are open

Every one, as [known-issues.md](known-issues.md) has it. LiDAR results are candidates only: no accuracy is accepted for them.

| Issue | In one line |
|---|---|
| KI-2 | LiDAR + camera: a result can pass every check and still be off by many centimetres |
| KI-3 | LiDAR + camera: the plane method is off in height by 1 to 22 cm on public data; the source is not found |
| KI-4 | LiDAR + IMU: the LiDAR's path came out 1.8 % short on one recording; cause not known |
| KI-7 | Resolved, with a limit: in the narrow band beyond the pictures' reach the lens model can be about 10 px off |
| KI-12 | Camera + IMU: IMU gaps about once a second can leave a distance slightly off that passes; shown, decides nothing |
| KI-13 | Resolved for the camera; camera + IMU and LiDAR + IMU still say ENOUGH right at the limit, so it can be taken back |
| KI-16 | Built, still open until it is measured on the Jetson: the wait at "Nearly there" |
| KI-17 | Resolved, except for very small tags: how an AprilGrid is printed can be decided wrongly there; state the board |
| KI-19 | Camera + IMU: between 0.5 and 0.9 of the motion agreement, ENOUGH can be taken back after Stop |
| KI-20 | Camera + IMU: with noisy poses the camera's path comes out far too small; the check refuses such a result |
| KI-21 | Built, still open until seen on the rig: own time stamps while collecting. LiDAR + IMU still counts by arrival |
| KI-22 | On the rig's AprilGrid pictures the corners are in effect not refined, because the pictures are blurred |
| KI-23 | Built, still open until seen on the rig and measured with a ruler: the warning for a bent board. A twisted board is not judged |
| KI-26 | Intrinsics exported and imported again have lost where they came from, so the note about KI-18 cannot appear for them |
| KI-30 | A result near a limit can pass or fail by half a pixel; read the value too |
| KI-31 | Fisheye cameras: the fit drops either no picture or a third of them, by tiny differences |
| KI-33 | With type larger than a desktop's the page does not hold everywhere; the type on the rig's screen is not known |
| KI-34 | An AprilGrid tag covered up to inside its black border can be read with false corners; seen in simulation only |
| KI-35 | An AprilGrid tag partly outside the picture is read with false corners, unless the setting above is used; the setting does not catch all |
| KI-36 | An AprilGrid tag can be read with a wrong number; seen once, in simulation |
| KI-37 | A line of the board file with another indentation is dropped without a word |
| KI-38 | LiDAR + IMU: a LiDAR odometry that has lost the vehicle is not noticed by its own check |
| KI-39 | Timed by arrival, one short wait of the computer looks like an IMU gap; one test fails now and then because of it |
| KI-40 | The number behind "hardly moved" sees pushes up and down, but hardly the level ones |
| KI-42 | A few badly wrong poses among thousands can make a camera + IMU recording fail its agreement check; the check does not say which it is |
| KI-43 | A result of a method the program does not know is shown as adopted and exported as formal; seen with 0.1.0 after going back, see below |
| KI-44 | No test reads the oldest two formats, `calibration_export.v1` and `capture/1`; no fault was seen |

### Not checked

- **The real Jetson: nothing of this version.** The ARM64 tests run on the PC in an emulated copy of the Jetson's system, which says nothing about speed.
- Not measured on the Jetson: the processor load while collecting, how many threads are best, the time of the trial fit (KI-16), of the search after Stop and of the
  check for a bent board (20 ms on the PC, 65 ms at most).
- Not seen: how large the type is on the rig's screen (KI-33).
- Not seen on the rig: ENOUGH in step 2 with the sensors' own stamps, and the bent-board warning on a board measured with a ruler.
- The checks on the device, B to E of [release-candidate.md](release-candidate.md), are to be done.

**Threads on the Jetson: nothing was chosen for it.** The search after Stop uses all processor cores but two, eight at most: 6 on a computer that shows 8 cores (0.1.0: half of them, 4).
Set in `search_threads()` in `src/engine/src/capture.cpp`. For trials, `MSCAL_CHECK_THREADS=<1 to 64>` in the environment of `mscal` or `mscal-gui` states another number, for that start only. The
calculation searches with as many threads as there are cores, eight at most, and the recorder writes pictures with half of them, four at most; both as in 0.1.0.

### Upgrading, and going back to 0.1.0

**No stored format changed** between 0.1.0 and this version: workspaces, tasks, runs, validations, exports and recordings keep their versions, and nothing is converted.
New runs, recordings and exports name `0.2.0~rc1` as the program that wrote them.

Tried on 2026-12-24 on the PC (x86), on copies of the rig's workspace of 2026-12-23, with a 0.1.0 built from 4922a9b:

| Tried | Seen |
|---|---|
| The new version opens the workspace as 0.1.0 left it | Every run, check and adoption is listed. The camera's result stays in use, with the note "Checked by an older program" |
| The new version writes into a copy (EuRoC's recordings: camera, and both camera + IMU methods, each checked and taken into use), then 0.1.0 opens it | Every run is listed, and what is in use stays in use |
| Reading, either way | No record changed. Only the lock file is written, and the folders `exports` and `params` are made where they were missing |

After going back, 0.1.0 does not know what is new, and does not always say so:

- **A result of the second camera + IMU method is shown as plain "Adopted" and exported as "formal" (KI-43).** The word "candidate" is gone. Before going back, take a result of the first method
  into use instead. 0.1.0 can neither calculate nor check with the second method; it says that it is not available.
- **The setting for AprilGrid tags at the picture's edge is ignored without a word:** 0.1.0 calculates with every tag, although its record of the run shows the setting.
- 0.1.0 has the errors listed under "Corrected" again. With an AprilGrid, do not use a camera calibration of one version for a camera + IMU calculation of the other: their
  corners differ by half a pixel (KI-18; not tried).

Install and go back (the owner, on the device). **The package of 0.1.0 is the file with this sha256, whatever its name is:**
`e68dac5c9b3ae20649e49b216135cffbe89ba2899f9dad39aaf7a33428f0ab10`. Names on a device may differ, and an older build can carry the plain name `mscal_0.1.0_arm64.deb`. So compare the sum before installing.

```
sudo apt install ./mscal_0.2.0~rc1+<time>.<commit>_arm64.deb    # upgrade
sha256sum <file of 0.1.0>                                       # going back: first compare with the sum above
sudo apt install ./<file of 0.1.0>                              # only when it is the same; apt says DOWNGRADED and asks: y
```

More on both, and on removing: [deployment.md](deployment.md). Copy the workspace first: `cp -a <workspace> <workspace>-before-0.2.0`.
