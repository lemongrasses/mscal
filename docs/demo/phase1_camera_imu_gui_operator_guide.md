# Phase 1 Camera + IMU GUI operator guide

This guide walks an operator through demonstrating the completed Phase 1 native GUI
(`mscal-gui`) calibration workflow. It covers the Camera intrinsics workflow, the
IMU Allan workflow, and the unified Reports / Export panel.

See also:
[demo checklist](phase1_camera_imu_gui_demo_checklist.md),
[native GUI workbench](../native_gui_workbench.md),
[calibration workflow design](../native_gui_calibration_workflow_design.md),
[Phase 1 consolidation](../manual_validation/camera_calibration_phase1_consolidation.md).

---

## 1. Purpose

This guide demonstrates the Phase 1 GUI calibration workflow:

- **Camera intrinsics workflow** — load a camera dataset, detect targets, review
  observations and coverage, run selection + calibration, review artifacts.
- **IMU Allan workflow** — load IMU CSV, preview raw six-axis data, run
  `imu-calibrate`, review Allan deviation curves and the noise summary.
- **Unified Reports / Export** — summarize Camera and IMU artifact bundles side by
  side and export a manifest + Markdown summary package.

This is a **Phase 1** workflow. It does **not** include stereo calibration,
camera-IMU extrinsic calibration, live streaming, or asynchronous execution.

---

## 2. Build and launch

```bash
bash scripts/check_env.sh
bash scripts/build_and_test.sh system-deps
cmake --build build/desktop-dev
./build/desktop-dev/apps/mscal_gui/mscal-gui
```

Display requirement:

- The interactive GUI requires a **real display** — native desktop, WSLg, VNC, or
  X11 forwarding that genuinely supports GLFW/OpenGL.
- If no OpenGL-capable display is available, use the **headless smoke commands**
  (Section 6) to validate the non-visual paths.
- `build/desktop-dev` is the GUI build (vcpkg, `MSCAL_WITH_GUI=ON`); `build/system-deps`
  is the baseline build used for the headless smoke binary in Section 6.

Path entry (M6j6): every workflow path row has an editable text field plus a
**Browse…** button that opens a native open-file / save-file / folder dialog
(NFD-Extended). Output rows also offer **Use Default**, which fills a
`/tmp/mscal/<session-name>/…` path without creating it. Manual typing and
pasting keep working; a leading `~` expands to `$HOME` when the edit is
committed (it never creates a repo-local `./~` directory). Cancelling a
dialog keeps the previous value. A status line under each row reports
`File found`, `Folder found`, `Will be created`, `Missing`, `Wrong file
type`, or `Permission error`.

---

## 3. Camera workflow demo

Step-by-step in the GUI:

1. Open **Camera Calibration** from the left sidebar.
2. Enter a session name, select **Image Folder** or **EuRoC Camera**, and choose
   the raw dataset folder.
3. Configure the checkerboard or AprilGrid dimensions directly under
   **Target**.
4. Set the sensor identifier and confirm the **Camera** image dimensions. The
   first readable dataset image supplies width and height automatically.
5. Click **Detect**. The GUI writes compatible target and camera YAML under
   `/tmp/mscal/<session-name>/generated` and manages detector output itself.
6. Confirm `target_observations.yaml` **auto-loads** after detection.
7. Confirm the detected-corner **overlay** appears on the image preview
   (checkerboard numeric IDs or AprilGrid tag-aware labels).
8. Confirm **coverage guidance** (3×3 image-space grid) is shown.
9. Click **Calibrate** (`select-target-observations` then `camera-calibrate`).
10. Confirm `artifacts.yaml` **auto-loads** into Artifact Review on success.
11. Review **result**, **quality** gate results, **residuals**, and the
    **calibration report** in Artifact Review.
12. Open **Reports / Export** and generate the summary package. A guided Camera
    run preselects the managed session `reports/` directory.

### Example real-data paths (local-only — not committed, may not exist on this machine)

```text
DATASET_ROOT=/home/point-3050/lemongrass/datasets/mscal/calibration_datasets

Checkerboard:
  camera source: $DATASET_ROOT/cam_checkerboard/mav0/cam0
  target settings: enter the checkerboard rows, columns, and square size
  workspace:      /tmp/mscal/<session-name>

AprilGrid:
  camera source: $DATASET_ROOT/cam_april/mav0/cam0
  target settings: enter tag rows, columns, size, spacing, and family
  workspace:      /tmp/mscal/<session-name>
```

These paths are **local examples only**. Do not assume they exist on every machine,
and do not commit real EuRoC data or `/tmp` outputs.

### Committed fixtures (no real data required)

For a demo without real datasets, the committed synthetic observations work with
the headless calibration smoke:

```text
observations: tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml
camera config: tests/fixtures/camera_configs/sensor_640x480.yaml
```

### Live Camera (fake/test source) demo (M8e)

Select **Live Camera (fake)** as the Source type instead of Image Folder /
EuRoC Camera:

1. Pick a fake profile: **Normal** (clean finalize), **Disconnect** (backend
   error mid-capture, produces a Partial recording), or **Overflow**
   (recording queue overflow before the writer attaches, shown independent
   of the still-flowing preview).
2. Click **Configure** -> **Open** -> **Start Recording**.
3. Watch the lifecycle state, duration, and counters (received, accepted,
   overflow/invalid rejected, written, sequence gaps, backend loss,
   timestamp anomalies, preview published/replaced).
4. Click **Stop Recording**.
5. On a **complete** recording, the panel automatically re-scans the
   recording as an Image Folder dataset (with the recorded sidecar
   timestamps) and continues the normal Detect -> Preflight -> Calibrate
   flow. On **Partial**/**Failed**, the status and error are shown and
   nothing is auto-loaded — the recording stays on disk for inspection.

This is a **deterministic fake for development and testing only** — there is
no real camera backend in this build (see Section 10).

### OpenCV Live Camera (real backend, generic smoke-test) demo (M8f)

Select **OpenCV Live Camera** as the Source type. This is the first real
Camera backend: `cv::VideoCapture` against a real camera device by index
(e.g. `0`) or a video file/image-sequence path. It is a **generic
smoke-test backend for validating the live Camera path end to end** — it is
**not** the final Basler/PTP industrial-camera backend.

1. Enter the device: a decimal index (e.g. `0` for `/dev/video0`) or a
   video file/image-sequence path.
2. Click **Configure** -> **Open** -> **Start Recording**. Opening a bad
   index/path fails with a structured error, shown next to Source state.
3. Watch the same lifecycle state, duration, and counters Live Camera
   (fake) shows. Timestamps are always **host-received** — this backend
   never claims device or PTP-synchronized timestamps.
4. Click **Stop Recording** (for a video file, acquisition also ends on its
   own at end-of-stream; Stop Recording still finalizes the manifest).
5. On a **complete** recording, the panel hands off into the existing
   Image Folder workflow exactly like Live Camera (fake).

Capability limitations shown in the panel: host timestamps only, no PTP, no
hardware trigger, no exposure/gain control, no device discovery.

### Basler/pylon Live Camera (production backend) demo (M8h)

Select **Basler/pylon Live Camera** as the Source type. This is the
industrial single-Camera backend on the Basler pylon SDK — the production /
PTP-capable backend, distinct from the generic OpenCV smoke-test one. It is
**optional and off by default**: the option is visible-but-disabled unless
the build was configured with `-DMSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND=ON`
against an installed pylon SDK (`/opt/pylon`, or `$PYLON_ROOT`).

1. Enter the device: blank for the first camera, a decimal index, a serial
   number, or `camemu://0` for the pylon camera emulator (no hardware
   needed; enable it with `PYLON_CAMEMU=1` in the environment).
2. Click **Configure** -> **Open** -> **Start Recording**. An invalid
   device selector fails with a structured error next to Source state.
3. The panel shows model, serial, image size/format, exposure, gain,
   observed frame rate, timestamp source, PTP status, and frame/drop
   counters. Device timestamps are preserved only when the camera provides
   them; this build makes no PTP-accuracy claim and performs no Camera-IMU
   synchronization.
4. Click **Stop Recording** to finalize.
5. On a **complete** recording, the panel hands off into the existing Image
   Folder workflow exactly like the other Camera sources.

Neither real Camera backend fabricates capabilities it lacks; the OpenCV
backend is host-timestamp-only, and the Basler backend surfaces only the
controls/metadata the connected device actually reports.

---

## 4. IMU workflow demo

Step-by-step in the GUI:

1. Open **IMU Calibration** from the left sidebar.
2. Enter a **session name** and select the raw **IMU CSV**.
3. Inspect the header and confirm the suggested timestamp, gyro, and accel
   mappings.
4. Confirm timestamp and measurement units plus the inferred sample rate, or
   enable a deliberate manual sample-rate override.
5. Click **Load / Preview** and confirm the raw gyro/accel six-axis preview.
6. Click **Calibrate**. The managed output is created under
   `/tmp/mscal/<session>/imu/calibration/`.
7. Confirm the Allan artifacts, full artifact bundle, and report auto-load.
8. Confirm the gyro/accel Allan deviation curves and noise summary table.
9. Open **Reports / Export** and generate the summary in the managed reports
   directory.

Existing artifact imports and output overrides remain available under the
collapsed **Advanced / Import Existing** sections.

### Committed fixture

```text
tests/fixtures/imu_allan/matlab_reference_input.csv
```

### Output

```text
/tmp/mscal_phase1_demo/imu_allan
```

The IMU bundle written by `imu-calibrate` contains `result.yaml`, `quality.yaml`,
`diagnostics.yaml`, `allan_curve.csv`, `allan_noise_summary.csv`,
`allan_noise_summary.yaml`, `calibration_report.md`, and `artifacts.yaml`
(with `calibration_type: imu_allan` and `sensor_id`).

### Live IMU (fake/test source) demo (M8e)

Select **Live IMU (fake)** as the Source type instead of CSV file. The
Configure -> Open -> Start Recording -> Stop Recording flow and the three
fake profiles (Normal / Disconnect / Overflow) are identical to Live Camera
above; the rolling preview shows six-axis gyro/accel values instead of frame
metadata. On a **complete** recording, the panel preloads the recorded
canonical `imu.csv` through the existing CSV mapping/preview path and
continues into Calibrate as usual. This is a **deterministic fake for
development and testing only** — there is no real IMU backend in this build.

---

## 5. Reports / Export demo

Step-by-step in the GUI:

1. Open **Reports / Export** from the left sidebar.
2. Confirm the **Camera artifact summary** (status, calibration_type, sensor_id,
   artifact path, report path).
3. Confirm the **IMU artifact summary** (same layout).
4. Set the **export directory**.
5. Click **Generate Summary Package**.
6. Inspect the generated files:

   - `unified_calibration_manifest.yaml`
   - `unified_calibration_summary.md`

### Output

```text
/tmp/mscal_phase1_demo/unified_report
```

The export only writes a lightweight manifest and Markdown summary referencing
existing on-disk artifact paths; no large artifact files are copied.

---

## 6. Headless validation commands

These run without a GUI display where possible (the GUI binary exits after the
requested smoke step). Use the `build/system-deps` binary for the baseline build.

```bash
bash scripts/check_env.sh
bash scripts/build_and_test.sh system-deps

# Basic launch smoke (no workflow)
./build/system-deps/apps/mscal_gui/mscal-gui --smoke-exit

# IMU CSV load smoke
./build/system-deps/apps/mscal_gui/mscal-gui \
  --imu-data-source tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-data-source-format auto \
  --smoke-exit-after-imu-load
```

Live-capture smoke (M8e; requires a `desktop-dev` build — fakes are only
linked into the GUI target):

```bash
rm -rf /tmp/mscal_phase1_demo_live_cam /tmp/mscal_phase1_demo_live_imu

./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --smoke-exit-after-live-camera-record \
  --live-capture-output-dir /tmp/mscal_phase1_demo_live_cam \
  --live-capture-fake-profile normal

./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --smoke-exit-after-live-imu-record \
  --live-capture-output-dir /tmp/mscal_phase1_demo_live_imu \
  --live-capture-fake-profile disconnect
```

OpenCV Live Camera smoke (M8f; requires a `desktop-dev` or `system-deps`
build — the backend links whenever `MSCAL_WITH_OPENCV_CAMERA_BACKEND=ON`,
the default in every preset). This example points at a real device index;
substitute a video file/image-sequence path when no camera is attached:

```bash
rm -rf /tmp/mscal_phase1_demo_opencv_cam

./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --smoke-exit-after-opencv-camera-record \
  --live-capture-output-dir /tmp/mscal_phase1_demo_opencv_cam \
  --opencv-camera-device 0
```

Representative IMU calibration smoke:

```bash
rm -rf /tmp/mscal_phase1_demo_imu_smoke

./build/system-deps/apps/mscal_gui/mscal-gui \
  --imu-calibrate-input tests/fixtures/imu_allan/matlab_reference_input.csv \
  --imu-calibrate-output-dir /tmp/mscal_phase1_demo_imu_smoke \
  --imu-calibrate-sensor-id imu0 \
  --imu-calibrate-profile default \
  --smoke-exit-after-imu-calibrate
```

Unified export smoke using the generated IMU output and the committed camera
artifact example:

```bash
rm -rf /tmp/mscal_phase1_demo_unified

./build/system-deps/apps/mscal_gui/mscal-gui \
  --unified-camera-artifacts examples/artifacts/camera_checkerboard_synthetic/artifacts.yaml \
  --unified-imu-artifacts /tmp/mscal_phase1_demo_imu_smoke \
  --unified-export-dir /tmp/mscal_phase1_demo_unified \
  --smoke-exit-after-unified-export
```

> Note: if `build/system-deps` was configured with `MSCAL_BUILD_APPS=OFF` (no
> `libcli11-dev`) or `MSCAL_WITH_GUI=OFF`, the `mscal-gui` binary may not be present
> in that tree. In that case use `build/desktop-dev/apps/mscal_gui/mscal-gui` for the
> headless smoke commands.

---

## 7. Presentation script

A concise 3–5 minute speaking script.

**Problem statement (~30s).**
"Multi-sensor calibration normally means juggling several command-line tools and
hand-checking YAML. mscal Phase 1 brings the monocular camera and IMU calibration
workflows into a single guided GUI: load data, run calibration, review results,
and export a combined report."

**Camera workflow (~60s).**
"In Camera Calibration I name the session, load a dataset, configure the target
and camera directly, and immediately see the image preview. I run detection, and the detected corners
overlay on the image with coverage guidance telling me where the board still needs
to appear. One click runs selection plus calibration, and the artifacts load straight
into the review panel — intrinsics, quality gates, residuals, and a calibration report."

**IMU workflow (~60s).**
"In IMU Calibration I select an IMU CSV, confirm the suggested columns, units,
and sample rate, then preview the raw six-axis data. Calibrate uses a managed
session workspace, and the Allan deviation curves, report, and noise summary
load automatically."

**Unified report (~45s).**
"Reports / Export shows the camera and IMU results side by side, and exports a
manifest plus a Markdown summary that references every artifact — a single handoff
artifact for a calibration session."

**Current limitations (~30s).**
"This is Phase 1: monocular camera and IMU only. Execution is synchronous — when you
click Run the GUI waits for the tool to finish. There is no stereo, no camera-IMU
extrinsics, and no live streaming. Session files preserve optional guided
Camera and IMU settings, but they do not persist subprocess run state."

**Next phase (~15s).**
"Phase 2 starts with stereo / multi-camera calibration design, then camera-IMU
extrinsics."

---

## 8. Known limitations

- Detector / camera calibration / `imu-calibrate` execution is currently **blocking**
  (the GUI thread waits for the subprocess to finish).
- No cancel button or progress bar.
- No one-click full pipeline ("Run All").
- Session files (`mscal.gui_session.v1`, Artifact Review -> Advanced / Session
  File) retain review references and optionally retain guided Camera and IMU
  configuration. Older files without the optional blocks remain valid. Process
  output and in-progress subprocess state are not persisted.
- Live IMU (M8e) uses only a **deterministic fake backend** for
  development and testing; there is no real IMU hardware stream in this
  build.
- OpenCV Live Camera (M8f) is a real backend, but a **generic smoke-test
  backend only** — not the final Basler/PTP industrial-camera backend. No
  device discovery, no PTP/synchronized timestamps, no hardware trigger,
  no exposure/gain control.
- No live camera stream is fed directly into detection or calibration —
  Live Camera (fake) and OpenCV Live Camera always record to a finite
  dataset first (record-then-calibrate), then the operator continues
  through the existing Detect -> Calibrate flow.
- No live IMU stream is fed directly into Allan calibration — Live IMU
  (fake) always records to a finite CSV dataset first.
- No stereo calibration.
- No camera-IMU extrinsic calibration.
- Real dataset paths are **local** and **not committed**.
- Old artifact bundles may not contain `calibration_type` and are shown as `unknown`
  (graceful degradation; no migration).

---

## 9. Troubleshooting

| Symptom | Likely cause / fix |
|---------|--------------------|
| GUI will not open (X11/GLFW/OpenGL error) | No OpenGL-capable display. Use a real desktop, WSLg, or VNC; otherwise use the headless smoke commands in Section 6. |
| Detection produces no `target_observations` | Wrong target-config geometry, wrong target type, or AprilGrid backend not built in this preset. Verify the target-config matches the board and that detection exit code is 0. |
| Camera calibration fails with quality **exit 3** | Calibration solved but quality gates failed. Artifacts are still written — open `quality.yaml` and `calibration_report.md` to read the gate decisions. Try more/better-distributed views. |
| IMU Allan artifacts do not load | Confirm the output directory contains `artifacts.yaml` (or `allan_curve.csv` + summary). Re-run `imu-calibrate` and check its exit code. |
| Reports / Export missing a Camera or IMU section | That sensor has not been run in this session, or the run state has no `artifacts.yaml`. Run the corresponding workflow first; the panel reads the most recent run state per sensor type. |
| Output directory permission errors | Choose a writable output directory (e.g., under `/tmp` or your home). Output dirs are auto-created but cannot override permission failures. |

---

## 10. Do not claim during a demo

- Do not claim stereo calibration is implemented.
- Do not claim camera-IMU extrinsic calibration is implemented.
- Do not claim real IMU hardware streaming is implemented — Live IMU is a
  deterministic fake/test source only (M8e).
- Do not claim OpenCV Live Camera (M8f) is the final industrial-camera
  backend — it is a generic smoke-test backend only. Do not claim it
  provides device timestamps, PTP synchronization, hardware trigger, or
  exposure/gain control.
- Do not claim execution is asynchronous.
- Do not claim all real datasets are committed.
