# Guide: calibrate a camera's intrinsics in the GUI

This walks once through the whole flow in `mscal-gui`:

**capture frames → calibrate → validate → adopt → export**

Every screenshot was taken from the real GUI, driven step by step through its widgets by the test
`Gui.GuideCameraIntrinsics` (`tests/unit/test_gui.cpp`). The pictures in this folder use 240
rendered checkerboard frames (synthetic data), so the repository holds no dataset images. The same test
run on the EuRoC `cam_april` recording gives the same screens, with an AprilGrid instead of the
checkerboard (101 frames accepted, 79 used to calibrate, fx 460.96, RMS 0.51 px).

## Before you start

Start the GUI on a workspace:

```
scripts/dev.sh run mscal-gui <workspace folder>
```

With no folder, use **File → Open workspace…** or **File → New project…**.

If you have no workspace yet, set one up with your own images first (once per camera):

1. **File → New project…** Choose an empty folder, then give the project a name.
2. **Sensors & datasets** tab:
   - Type a sensor name (e.g. `cam0`), keep the role `camera`, then click **Add sensor**.
3. Still on **Sensors & datasets**, click **Import dataset…**:
   - **Browse…** to the folder with the images: an EuRoC-style `mav0/` folder, or a plain folder of images.
   - Keep the reader on `auto`.
   - In the stream table, bind the image stream to `cam0`.
   - Click **Import**. The data stays where it is; mscal only records its fingerprint.
4. **Tasks & runs** tab:
   - Click **New task** and fill in a name.
   - Choose the camera, the dataset, the algorithm *Camera intrinsics (target-based, OpenCV)* and the target. For the target, either enter the checkerboard rows, columns and square size, or click **Load Kalibr YAML…** for an AprilGrid.
   - Click **Create task**.

## 1. Status: nothing adopted yet

![Status tab, empty](img/01_status_empty.jpg)

The **Status** tab lists the *Active* calibration for each sensor. A new workspace has none.

## 2. Sensors and datasets

![Sensors & datasets tab](img/02_sensors_datasets.jpg)

The camera `cam0` and the image dataset `board_sweep` are registered. The dataset's image stream
is bound to `cam0` (*images → cam0*).

## 3. The task

![Tasks & runs tab with the prepared task](img/03_task.jpg)

The task fixes everything a run needs:
- sensor, dataset, algorithm and target;
- the camera model (`pinhole-radtan`);
- **Validation data**: `holdout`, fraction 0.20. One in five calibration frames is kept back and only used to check the result.
- the acceptance checks with their thresholds.

Click **Capture frames…** to choose the frames visually instead of using the whole recording.

## 4. The capture window

![Capture window at the first frame](img/04_capture_start.jpg)

The window replays the dataset frame by frame:

- **Play** runs through the recording; **Step** advances one frame. You can also drag the slider.
- The label at the top left tells you what happened to the current frame:
  - `no board`: the target is not fully visible.
  - `detected`: the target was found, but the pose is too similar to an accepted frame.
  - `accepted`: the frame was kept.
- With **Auto-accept new board poses** on, a frame is kept when its board position, size or tilt is new. This is the rule used by ROS `camera_calibration`.
- **Accept frame** and **Reject frame** override the rule for the frame on screen.

## 5. Filling the coverage bars

![Capture window while scrubbing](img/05_capture_scrubbing.jpg)

The four bars show how much of the needed variety the accepted frames already cover:
- **X / Y**: where the board is in the image;
- **Size**: how near or far the board is;
- **Skew**: how much the board is tilted.

Detected corners are drawn in green. **Calibrate** becomes available (green) when every bar is full
or at least 40 frames are accepted ("coverage good"). Filling the bars as far as the recording
allows still gives a better calibration.

## 6. Ready to calibrate

![Capture window, coverage good](img/06_capture_ready.jpg)

81 frames are accepted here. The **Task name** field names the new task that will hold exactly
these frames. Click **Calibrate**.

## 7. The run finished

![Task view after the run](img/07_run_finished.jpg)

The capture window closes and the run starts on the new task, *intrinsics (captured)*.

It ends with *succeeded — solved pinhole-radtan from 65 views*. Of the 81 accepted frames, 20% were held out for validation, so 65 were used to solve.

You can also click **Run** on any task to calibrate without the capture window, using every frame of the dataset.

## 8. History: the run and its result

![History tab with the run selected](img/08_history_run.jpg)

The **History** tab lists every run; runs are never changed or deleted. Selecting a run shows its
result: fx, fy, cx, cy, the distortion and the reprojection RMS.

Click **Validate (acceptance)** to check it against the task's acceptance thresholds.
- **Validate (exploratory)** runs the same checks but cannot be adopted.
- The **Evidence** tab shows the plots and images the run wrote.
- The **Run record** tab shows the full record.

## 9. The validation

![Validation passed with the check table](img/09_validation.jpg)

Each check has a class, a value, a threshold and a status:

| Class | Meaning |
|---|---|
| mandatory | must pass, cannot be switched off |
| required | must pass, threshold can be set in the task |
| optional | counts only when enabled (*optional (off)* = not counted) |
| advisory | for information only, never decides the outcome |

Here every check passed, including the held-out RMS (0.23 px against the frames that were not used to solve). The validation outcome is **passed**.

## 10. Adopt

![Adopt dialog with the proposed values](img/10_adopt_dialog.jpg)

Select the passed validation, then click **Adopt selected validation…**.
- The dialog compares the current Active values (none yet) with the proposed ones.
- Add a note if you like, then click **Adopt**.

Only a validation that passed in acceptance mode can be adopted. Each adoption is appended as a new event, so you can always see what was Active before.

## 11. Status: the Active result

![Status tab with the Active result](img/11_status_active.jpg)

The **Status** tab now shows the camera's Active run, when it was adopted, and its state, `valid`.

If something it depends on changes later (for example the dataset files no longer match their fingerprint), the state becomes `NOT VALID`. The **Reasons** column says why.

## 12. Export

![Export confirmation](img/12_export_done.jpg)

Select the row, then click **Export selected Active result…** and choose a folder. The export
contains:

| File | Content |
|---|---|
| `calibration.json` | the result with its provenance (run, validation, adoption) |
| `opencv_camera.yaml` | camera matrix and distortion for OpenCV (`cv::FileStorage`) |
| `camchain.yaml` | Kalibr camchain format; written only for 4 distortion coefficients (Kalibr radtan has no k3) |
| `report.html` | a readable report with the checks and evidence |

## Notes

- The capture window replays recorded data only. Live cameras are not connected yet; that needs a
  hardware test first (ADR-0006).
- The same flow is available from the command line (`mscal task …`, `mscal run …`, `mscal validate …`,
  `mscal adopt …`, `mscal export …`). The GUI and CLI call the same engine.
- To regenerate these screenshots, run:

  ```
  MSCAL_GUIDE_SYNTHETIC=1 MSCAL_GUIDE_DIR=docs/guide/img QT_QPA_PLATFORM=offscreen build/dev/bin/test_gui --gtest_filter='*GuideCameraIntrinsics*'
  ```

  Without `MSCAL_GUIDE_SYNTHETIC` and with `MSCAL_DATASETS` set, the test uses EuRoC; never commit those images.
