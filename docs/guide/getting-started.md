# Guide: your first calibration in the GUI

The GUI opens on the simple page ([collect.md](collect.md)), which is enough for the camera and camera + IMU. This
guide covers the pages behind its **Advanced…** button. It walks once through them, led by the **Workflow** page:

**Workflow → create task → capture frames → calibrate → validate → adopt → look at the result → export**

Every screenshot was taken from the real GUI, driven through its widgets by the test
`Gui.GuideFirstCalibration` (`tests/unit/test_gui.cpp`). The example rig has a camera `cam0` with a
recording, and an IMU `imu0` without data yet. The pictures use 240 rendered checkerboard frames
(synthetic data), so the repository holds no dataset images. The same run on EuRoC `cam_april`
(AprilGrid) gives the same screens: 101 frames accepted, 79 used to solve, RMS 0.59 px, validation passed.

## Before you start

Start the GUI:

```
scripts/dev.sh run mscal-gui [workspace folder]
```

Without a folder it opens `~/mscal-calibration`. Use **File → New project…** to create another workspace, or **File → Open workspace…** to
open one. Then add the rig on the **Sensors & datasets** tab:

1. For each sensor, type a name (e.g. `cam0`), choose its role (camera, imu, lidar), then click **Add sensor**.
2. Click **Import dataset…** and **Browse…** to a recording: an EuRoC-style `mav0/` folder, a plain folder of images, or KITTI raw.
   - Bind each stream to its sensor in the table.
   - Click **Import**. Data stays where it is; mscal records a fingerprint to notice later changes.

You don't need to know in which order to calibrate: the Workflow page works it out.

## 1. The Workflow page

![Workflow page at the start](img/01_workflow_start.jpg)

The **Workflow** tab is the first page. It shows:

- **Next step**: what to do now, with one button that does it.
- **Sensors**: each sensor, how many of its calibrations are done, how many data streams it has.
- **Calibrations**: every calibration this rig needs, built from your sensors. Each calibration
  declares which sensors it takes and which results it needs, so mscal decides the steps itself.
  - **Stage 1** needs nothing else: intrinsics of each camera, noise of each IMU.
  - **Stage 2** uses results from stage 1: camera–IMU needs the camera's intrinsics first, so it
    *waits for step 1*.
- The panel below shows the selected step:
  - what it needs (✓ when that result is adopted);
  - which recordings can be used, and **Recording**, which describes what a good recording for this
    calibration looks like;
  - the tasks belonging to the step.

States you will see:

The same state names appear on the Workflow page, the Status tab, in History, in `mscal status` /
`mscal workflow` and in exports (`"state"` in `calibration.json`):

| State | Meaning |
|---|---|
| ○ Not started — create a task / run the task | suitable data is there |
| ○ Needs data | no recording of these sensors yet: import one |
| ○ Needs suitable data | a recording is there but cannot be used; **Not suitable** says why (e.g. *imu0 has 72 s of data; IMU noise needs 2.0 h or more with the IMU at rest*, or an empty stream) |
| ◌ Waiting for step N | an earlier step must be adopted first |
| … Running | a run is in progress |
| ✗ Run failed | the run stopped with an error; the result viewer says why and what to check |
| ■ Run cancelled / Run aborted | you cancelled it, or it was interrupted (e.g. the program was closed); run it again |
| ● Not validated | the run succeeded; validate it |
| ✗ Validation failed / inconclusive | at least one check did not pass; the result viewer lists them with what to change |
| ● Validated — ready to adopt | adopt it (you confirm in a dialog; results that did not pass can never be adopted) |
| ✓ Adopted | done |
| ✓ Adopted as candidate — accuracy not formally accepted | LiDAR–camera and LiDAR–IMU: a passed validation is not a formal accuracy acceptance (known issues KI-2/3/4) |
| ↻ Outdated — *reason* | something it depends on changed: *upstream result changed* (an earlier step was recalibrated), *data changed or missing*, *acceptance settings changed*, or *an earlier step is not valid*; the step offers what to do |

Clicking a sensor on the left shows only its calibrations.

**When a step cannot be done now** (no suitable recording, or a validation that keeps failing), select it
and click **Not now**. The step keeps its state on the page, but the Next button moves on to the other
steps. **Back in the plan** undoes it. Failed steps never block the rest: the Next button first finishes
started work, then starts new steps, and only then comes back to failed ones.

**Recalibrating:** running an adopted calibration again keeps the adopted result until the new one is
validated and adopted; the Next button leads through that. Results that used the old one are then
shown as *Outdated — upstream result changed*.

## 2. Where the data comes from

![Sensors & datasets tab](img/02_sensors_datasets.jpg)

The **Sensors & datasets** tab lists the sensors and the imported recordings. Here the folder
`board_sweep` is bound to `cam0`. `imu0` has no data yet, which is why its steps need data.

## 3. Create the task (prefilled)

![Tasks page with the prefilled task](img/03_task_prefilled.jpg)

On the Workflow page, click **Create task…**. The **Tasks & runs** page opens with a new task already
filled in: the calibration, the sensor, a recording that fits, and a name.

Check the parts only you know:
- **Target**: the board's rows, columns and square size; for an AprilGrid, click **Load Kalibr YAML…**.
  **Small black squares** can stay at "the program decides"; choose only when you know which is right for this board and camera. In a
  board file the same is `separateCorners: 1` (separate) or `0` (do not), and `tagBorderBits: 1` or `2`.
  An AprilGrid tag that is partly outside the picture can be read with false corners. `edgeMarginPx: 4` in the board file leaves out
  every tag with a corner nearer than 4 px to the edge of the picture; whole tags there are lost too. Without the line every tag is used.
  Give the line the same indentation as the others; otherwise it is ignored without a word.
  A checkerboard whose squares are **not square** (many prints are not to the same scale both ways): press the small button with the measured board
  beside the square size and type the two distances between the outermost inner corners, by ruler. The picture in the simple page's settings shows where it goes.
  This keeps the board's own fault out of fx against fy; it does not make the focal length right (KI-63).
  From a file it is `colSpacingMeters` (from one column of corners to the next) and
  `rowSpacingMeters` (from one row to the next) instead of `squareSizeMeters`. Measure between the outermost inner corners and divide: 478 mm
  along 9 corners is 0.05975. It needs more corners one way than the other.
  If another task already uses the same recording or camera, its target is copied.
- **Settings**: e.g. `pinhole-equi` for a wide-angle lens.
  The mouse wheel scrolls the page; it changes a number or a choice only after you click into it.
- **Validation data**: by default 20 % of the frames are held back to check the result.

Then click **Capture frames…** to choose the frames yourself. Alternatively, click **Create task**
and then **Run** to use the whole recording.

## 4. The capture window

![Capture window at the first frame](img/04_capture_start.jpg)

The capture window replays the recording frame by frame.
- **Play** runs through it; **Step** advances one frame, or drag the slider.
- The label at the top left says what happened to the frame on screen:
  - `no board`: the target is not fully visible;
  - `detected`: the target was found, but the pose is too similar to a kept frame;
  - `accepted`: the frame was kept.
- With **Auto-accept new board poses** on, a frame is kept when the board's position, size or tilt is
  new (the rule of ROS `camera_calibration`). **Accept frame** / **Reject frame** decide by hand.

## 5. Fill the coverage bars

![Capture window while scrubbing](img/05_capture_scrubbing.jpg)

The bars show how much variety the kept frames cover:
- **X / Y**: where the board is in the image;
- **Size**: how near or far the board is;
- **Skew**: how much the board is tilted.

Detected corners are drawn in green.

**Radial reach toward the image edge** shows how far out from the image centre the kept frames
reach, compared with the area the result will be validated for (the lit image, or an area you
declare). It predicts the validation check `radial_coverage` and draws on the frame:
- green circle: reached by the corners of kept frames from at least two separate holds of the target (frames
  that will be held back for validation don't count). Two frames less than two seconds apart that look alike are one hold;
- dashed circle: edge of the area of use;
- amber band: beyond the data but within one grid cell. `radial_coverage` still passes, but the
  distortion there is **extrapolated**, and errors of several pixels are possible (KI-7);
- red band: further out than that. `radial_coverage` will fail.

The bar turns green when the data reaches the edge, amber when only the tolerated band is missing,
and red when the check would fail. To remove a band, record views with the target nearer the image
edges and corners. If only the centre of the image matters (for example a fisheye whose rim is never
used), set **Area of use** to a radius in pixels instead. The task then declares it, the result is
validated only within it, and a camera–IMU calibration that uses these intrinsics leaves out the
corners outside it. The figures are an estimate before calibration: they are measured from the image centre,
while the validator uses the solved principal point.

## 6. Calibrate

![Capture window, coverage good](img/06_capture_ready.jpg)

**Calibrate** turns blue when every bar is full or at least 40 frames are kept. It's still better to
fill the bars as far as the recording allows. **Task name** names the task that will hold exactly
these frames. Click **Calibrate**: the window closes and the run starts.

## 7. The run finished

![Task page after the run](img/07_run_finished.jpg)

*succeeded — solved pinhole-radtan from 65 views*: of 81 kept frames, 20 % were held back for
validation, so 65 were used to solve.

## 8. Back to the Workflow: validate

![Workflow page: validate](img/08_workflow_validate.jpg)

The Workflow page now shows **● Not validated** for this step, and the Next button says **Validate**. Click it.

## 9. The validation

![Validation passed with the check table](img/09_validation.jpg)

The **History** page opens on the validation of this run. Each check has a class, a value, a
threshold and a status:

| Class | Meaning |
|---|---|
| mandatory | must pass, cannot be switched off |
| required | must pass; threshold can be set in the task |
| optional | counts only when enabled (*optional (off)* = not counted) |
| advisory | information only, never decides the outcome |

Here every check passed, including the error on the held-back frames.

## 10. Adopt

![Adopt dialog with the proposed values](img/10_adopt_dialog.jpg)

Back on the Workflow page the step shows **● Validated — ready to adopt**. Click **Adopt…**.
- The dialog compares the currently adopted values (none yet) with the proposed ones.
- Add a note if you like, then click **Adopt**.

Only a validation that passed in acceptance mode can be adopted. Each adoption is kept, so you can
always see what was adopted before.

## 11. Done, and what comes next

![Workflow page after adoption](img/11_workflow_done.jpg)

The camera intrinsics step is **✓ Adopted**, and `cam0` shows *1 of 2 calibrations adopted*.

Camera–IMU no longer waits for the intrinsics, but it needs a recording with camera and IMU together.
The next step asks for IMU data: **Import data…**. Its **Recording** line says what to record, here
*the IMU at rest for 2 h or more*.

## 12. Look at the result

![History page, Result tab](img/12_result_top.jpg)

Select a step and click **View result**. The History page opens on the **Result** tab. Every kind of
calibration shows the same parts in the same place:
- at the top, the state (the same name as on the Workflow page), the run status and the validation outcome;
- **Why it did not pass** (red box, only when something failed): for a failed validation, each failed
  check with the measured value, the limit and what to change; for a failed run, the message, what the
  run recorded, and a checklist for this calibration (e.g. the board's inner corners and square size);
- the caution for LiDAR results;
- for a result with two sensors, a drawing of where one sits relative to the other ([how to read it](collect.md));
- the values, and **Quality** hints: ✓ good, ℹ information, ▲ worth improving, ✗ problem. Hints say
  what to change in the recording;
- the plots for this kind of calibration, then tables, views and evidence images.

The **Validate**, **Adopt** and **Export** buttons are always above these tabs on the History page, and
the **History** run list shows each run's state in the same words.

![The whole camera intrinsics result](img/13_result_full.jpg)

For camera intrinsics, the Result tab shows:

| Part | What to look for |
|---|---|
| Reprojection residuals | each corner's error; a round cloud centred on 0 is good |
| Error per view | views far above the others are usually blurred or partly detected |
| Where the corners are | empty regions (often corners and edges) are not measured, only extrapolated |
| Error against distance from the centre | a mean that rises towards the edges means the distortion model does not fit there |
| Views | each frame with detected (green) and reprojected (red) corners, worst first; yellow lines show the error ×10 |

On EuRoC `cam_april` this tab warns that errors grow towards the edges (0.96 px against 0.33 px near
the centre) and suggests `estimate_k3`, a real case of a hint that leads to a better calibration.

Other calibrations show their own plots and hints:

| Calibration | Shows |
|---|---|
| IMU noise | Allan deviation per axis with the fitted noise lines; recording length and motion hints |
| Camera–IMU, LiDAR–IMU | correlation against time shift, rotation about each axis against the minimum (says which axis to rotate more about), first vs second half; LiDAR–IMU also the LiDAR trajectory |
| LiDAR–camera | board table, board distances (warns when all boards are far away), LiDAR points drawn on the camera image |

A failed check always comes with advice for that calibration.

## 13. Export

![Export confirmation](img/14_export_done.jpg)

On the Workflow page, select an adopted step and click **Export…** (or use the **Status** tab), then
choose a folder:

| File | Content |
|---|---|
| `calibration.json` | the result with its provenance (run, validation, adoption) and any caution |
| `opencv_camera.yaml` | camera matrix and distortion for OpenCV (`cv::FileStorage`) |
| `camchain.yaml` | Kalibr camchain format; only for 4 distortion coefficients (Kalibr radtan has no k3) |
| `report.html` | a readable report with the checks |

## Notes

- The other tabs are still there for direct work: **Status** (adopted results and their state),
  **Tasks & runs** (all tasks and their settings), **History** (every run, validation and adoption;
  nothing is ever changed or deleted).
- The pages show times in this computer's local time, as recording folders
  are named. Records, exports and `mscal` output hold UTC, which the page shows when you point at a time.
- **Check data** on the Workflow page re-reads the dataset fingerprints, to notice changed or missing
  recordings.
- The capture window replays recordings only. Live cameras come later, through the camera's own SDK,
  after a hardware test.
- The same flow is available from the command line, e.g. `mscal workflow` prints the plan and next step.
  The GUI and CLI use the same engine.
- To regenerate these screenshots, run:

  ```
  MSCAL_GUIDE_SYNTHETIC=1 MSCAL_GUIDE_DIR=docs/guide/img QT_QPA_PLATFORM=offscreen build/dev/bin/test_gui --gtest_filter='*GuideFirstCalibration*'
  ```

  Without `MSCAL_GUIDE_SYNTHETIC` and with `MSCAL_DATASETS` set, the test uses EuRoC; never commit those images.
