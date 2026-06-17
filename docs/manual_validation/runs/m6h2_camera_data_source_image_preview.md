# M6h2 — Camera data source selector and image preview

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6h2-camera-data-source-image-preview` |
| Base | `wave/phase1-m6h1-native-gui-session-shell` (`8f89c88`) |
| Status | **Done** — camera data source panel committed |

Related:
[M6h1 session shell](m6h1_native_gui_session_shell.md),
[M6h0 architecture](../../../docs/native_gui_calibration_workflow_design.md),
[native GUI workbench](../../native_gui_workbench.md).

---

## 1. Scope

Turn the Camera Calibration mode placeholder into a working panel:

- choose `image_folder` or `euroc_camera` data source
- scan the dataset (list frames, read timestamps)
- show dataset diagnostics (frame count, rate, duration, warnings)
- preview one selected frame as a texture

Detection, target setup, and calibration run remain future waves (M6h3–M6h5).

---

## 2. Supported data source types

| Type | CLI equivalent | GUI format name |
|------|----------------|-----------------|
| `ImageFolder` | `--image-format image_folder` | "Image Folder" |
| `EurocCamera` | `--image-format euroc_camera` | "EuRoC Camera" |

EuRoC path example: `<DATASET_ROOT>/cam_april/mav0/cam0`
Image folder path example: any directory with PNG/JPEG/BMP/TIFF images

---

## 3. GUI fields added

**Data Source section:**
- Source type combo (None / Image Folder / EuRoC Camera)
- Path text input
- Sensor ID text input (default: `cam0`)
- "Scan / Load Dataset" button
- Error / status message

**Dataset Summary section:**
- Adapter name and detected format
- Frame count
- First / last frame path
- Timestamp source (if available)
- Duration and rate (if timestamps available)
- Non-monotonic / gap warnings

**Image Preview section:**
- Frame index slider
- Selected frame filename and timestamp
- Inline image preview (OpenGL texture, aspect-ratio preserved, max 640 px wide)
- Image load error display (non-crashing)

**Next Steps section:**
- Disabled placeholder buttons for Target Setup, Detection Preview (M6h3), Coverage Guidance (M6h4), Calibration Run (M6h5)

---

## 4. New types

| File | Type |
|------|------|
| `camera_data_source_panel.hpp` | `CameraDataSourceType` enum (None, ImageFolder, EurocCamera) |
| `camera_data_source_panel.hpp` | `CameraDataSourceConfig` struct |
| `camera_data_source_panel.hpp` | `CameraFramePreview` struct |
| `camera_data_source_panel.hpp` | `CameraDatasetPreviewState` struct |
| `camera_data_source_panel.hpp` | `CameraDatasetScanResult` struct |

---

## 5. New binary smoke option

```
--camera-data-source <path>
--camera-data-source-format <image_folder|euroc_camera|auto>
--smoke-exit-after-camera-load
```

Performs a headless dataset scan (no display required) and exits 0/1.

---

## 6. Manual test commands

```bash
# Default launch — starts at Home / Session
./build/desktop-dev/apps/mscal_gui/mscal-gui

# Navigate to Camera Calibration, enter:
#   Source type: EuRoC Camera
#   Path: /home/point-3050/lemongrass/datasets/mscal/calibration_datasets/cam_april/mav0/cam0
#   Sensor ID: cam0
# Click "Scan / Load Dataset" → expect ~1450 frames, 20 Hz, 72 s duration
# Move slider → image preview updates

# Image folder:
#   Source type: Image Folder
#   Path: tests/fixtures/images/aprilgrid_synthetic
# Click "Scan / Load Dataset" → expect 4 frames, no timestamps
```

---

## 7. Headless smoke results

```
--smoke-exit:
  ok                                              PASS

--open-artifacts --smoke-exit-after-load:
  ok (type=camera-calibrate)                      PASS

--camera-data-source image_folder fixture --smoke-exit-after-camera-load:
  ok (frames=4 format=camera_image_folder)        PASS

--camera-data-source euroc_camera fixture --smoke-exit-after-camera-load:
  ok (frames=3 format=euroc_camera)               PASS
```

---

## 8. Artifact review compatibility

- Existing Artifact Review mode: unchanged.
- `--open-artifacts` still selects ArtifactReview mode.
- Report preview crash (M6g4 fix): still fixed.

---

## 9. Manual validation note

Interactive visual validation requires X11 or Xvfb.
This host uses SSH without OpenGL-capable X forwarding.

Headless smoke validates:
- image_folder adapter scans committed `tests/fixtures/images/aprilgrid_synthetic/` (4 frames).
- euroc_camera adapter scans committed `tests/fixtures/euroc/euroc_camera_minimal/` (3 frames).
- Artifact review bundle load unchanged.

Full interactive testing (slider, image preview) requires a desktop session.

---

## 10. Known limitations

- No target detection — detect-targets-debug not called from GUI yet (M6h3).
- No overlay — detected corners/tags not drawn (M6h3).
- No camera-calibrate launch (M6h5).
- No coverage guidance (M6h4).
- No session file persistence — dataset path/type not saved.
- No live camera streaming.
- Image preview texture leaked on panel destruction (workbench process exit cleans up via GL context teardown).

---

## 11. Next waves

| Wave | Goal |
|------|------|
| M6h3 | Camera target detection preview — run detect-targets-debug, overlay detected corners |
| M6h4 | Coverage guidance — image-space coverage grid, selected-view diversity |
| M6h5 | Calibration run integration — call camera-calibrate from GUI, progress display |
| M6i1 | IMU artifact contract audit — prerequisite for IMU GUI |
