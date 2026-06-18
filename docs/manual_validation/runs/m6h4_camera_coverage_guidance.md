# M6h4 — Camera coverage guidance prototype

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6h4-camera-coverage-guidance` |
| Base | `wave/phase1-m6h3-camera-target-observation-preview` (`7497e19`) |
| Status | **Done** — coverage guidance panel committed |

Related:
[M6h3 target observation preview](m6h3_camera_target_observation_preview.md),
[M6h2 camera data source](m6h2_camera_data_source_image_preview.md),
[native GUI workbench](../../native_gui_workbench.md),
[calibration workflow design](../../native_gui_calibration_workflow_design.md).

---

## 1. Scope

Add initial image-space coverage guidance to the Camera Calibration mode,
computed directly from a loaded `target_observations.yaml` without running
calibration.

The coverage panel is a **guidance tool only** — it is NOT a formal calibration
quality gate. It provides simple hints to help the user collect better data.

---

## 2. Coverage method

### 3×3 image-space grid

All detected 2D corner/tag points from the loaded observations are projected
onto a 3×3 grid dividing the image into thirds (horizontally and vertically).

- Grid cell `(row, col)` where `row = floor(y/H * 3)`, `col = floor(x/W * 3)`.
- A cell is **covered** if it has at least one observation point.
- `image_area_coverage_ratio = covered_cells / 9.0`.

### Detected frame ratio

- `detected_frame_ratio = frames_with_observations / total_frames`
- `total_frames` is taken from the camera dataset frame count if loaded;
  otherwise from the `frame_count` field in the observations YAML header.

### Status thresholds (conservative, for GUI guidance only)

| Status | Conditions |
|--------|------------|
| Good | ≥7/9 cells covered, center covered, ≥3 corners covered, ≥20 detected frames |
| Partial | 4–6 cells covered (or <20 frames with otherwise good coverage) |
| Poor | ≤3 cells covered |
| Insufficient | 0 detected frames |

Thresholds are centralized in `camera_coverage_guidance.cpp` as named constants:
`kGoodCellsThreshold`, `kGoodFramesThreshold`, `kCornerCellsRequired`, `kPartialCellsThreshold`.

### Image size requirement

Image width and height must be known to map corner coordinates to grid cells.
Source priority:
1. Currently loaded image texture (`current_image.width/height` from data source panel)
2. Nothing else in this wave (sensor.yaml not yet loaded)

If no image has been loaded, the panel shows:
"Image size unavailable. Load a camera data source first."

---

## 3. New types

| Type | Fields |
|------|--------|
| `CameraCoverageCell` | `observation_count`, `covered` |
| `CameraCoverageSummary` | `valid`, `image_width/height`, `frame_count`, `detected_frame_count`, `total_observation_count`, `detected_frame_ratio`, `image_area_coverage_ratio`, `grid_3x3` (array 9), `top_left_covered` … `bottom_right_covered`, `guidance_messages` |
| `CoverageSmokeScanResult` | `ok`, `covered_cells`, `coverage_ratio`, `status`, `error` |

---

## 4. GUI fields added

After the **Target Observations** section, a new **Coverage Guidance** section shows:

- Detected frames / total frames
- Detection rate (%)
- Total observations
- Covered cells / 9 (covered cells count)
- Area coverage (%)
- Status: Good / Partial / Poor / Insufficient (color-coded)
- 3×3 coverage grid table — each cell shows `covered n=N` or `missing`
- Guidance messages (list of concise hints)

In the **Image Preview** section:

- "Show coverage grid" checkbox (draws 3×3 dividing lines over image preview
  as a semi-transparent grid overlay)

---

## 5. Guidance messages

| Trigger | Message |
|---------|---------|
| 0 detected frames | "No detected frames. Load a target_observations.yaml with successful detections before calibrating." |
| < 20 detected frames | "Few frames have detections (N). Add more successful target observations before calibration." |
| Any uncovered cell | "The <top-left/top-right/…/bottom-right> image area is under-covered. Add views with the target near that region." |
| Center only, no corners | "Coverage is concentrated near the center. Add views with the target near image corners." |
| Edges only, no center | "Coverage is concentrated near the image edges. Add center views." |
| All conditions met | "Coverage looks broad enough for an initial calibration run." |

---

## 6. Smoke commands

```bash
# No image dims — exercises image_size_unavailable path
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --target-observations tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml \
  --smoke-exit-after-coverage
# Expected: smoke-exit-after-coverage: ok (status=image_size_unavailable)

# With image dims — real coverage computation
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --target-observations tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml \
  --smoke-image-width 640 --smoke-image-height 480 \
  --smoke-exit-after-coverage
# Expected: smoke-exit-after-coverage: ok (covered_cells=4 coverage=44% status=Partial)

# AprilGrid fixture at 640x480
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --target-observations tests/fixtures/target_observations/aprilgrid_synthetic.yaml \
  --smoke-image-width 640 --smoke-image-height 480 \
  --smoke-exit-after-coverage
# Expected: smoke-exit-after-coverage: ok (covered_cells=9 coverage=100% status=Partial)
# Note: 9/9 cells but Partial because only 9 frames < kGoodFramesThreshold (20).
```

---

## 7. Manual GUI validation steps

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui
```

1. Navigate to **Camera Calibration** in the sidebar.
2. Load a camera data source (e.g., EuRoC or image folder).
3. Scroll down to **Target Observations**.
4. Enter path to a `target_observations.yaml` file and click **Load Observations**.
5. Scroll down to **Coverage Guidance**:
   - Verify detected frames / total frames ratio is correct.
   - Verify the 3×3 grid table shows coverage per cell.
   - Verify status message (Good / Partial / Poor).
   - Verify guidance messages list makes sense.
6. Enable **Show coverage grid** checkbox in Image Preview.
   - Verify faint dividing lines appear over the image.
7. Move the frame slider — coverage panel should remain stable (it's summary level).
8. Confirm no crash.

### With real EuRoC data (manual only, do not commit paths)

```bash
# Generate observations externally:
mscal detect-targets-debug \
  --images $DATASET_ROOT/cam_checkerboard/mav0/cam0 \
  --image-format euroc_camera \
  --target-config tests/fixtures/target_configs/checkerboard_7x10.yaml \
  --output-dir /tmp/mscal_m6h4_chk

# Then launch:
./build/desktop-dev/apps/mscal_gui/mscal-gui
```

Load the EuRoC dataset and `/tmp/mscal_m6h4_chk/target_observations.yaml`.
Expect ~1450 frames; a well-collected EuRoC calibration dataset should show
**Good** status with broad corner coverage.

---

## 8. Headless smoke results

```
--smoke-exit: ok                                              PASS
--open-artifacts --smoke-exit-after-load: ok                  PASS
--camera-data-source image_folder --smoke-exit-after-camera-load: ok  PASS
--target-observations checkerboard --smoke-exit-after-target-load: ok PASS
--target-observations checkerboard --smoke-exit-after-coverage (no dims): ok (status=image_size_unavailable)  PASS
--target-observations checkerboard 640x480 --smoke-exit-after-coverage: ok (covered_cells=4 coverage=44% status=Partial)  PASS
--target-observations aprilgrid 640x480 --smoke-exit-after-coverage: ok (covered_cells=9 coverage=100% status=Partial)    PASS
```

---

## 9. Manual visual validation note

Interactive visual validation requires X11 or Xvfb with OpenGL.
This host uses SSH without OpenGL-capable X forwarding.

Headless smoke validates:
- Coverage computation with no image dims (image_size_unavailable path).
- Coverage computation with 640×480 dims for both checkerboard and aprilgrid fixtures.
- All prior smokes (data source, target obs, artifact review) unchanged.

Full interactive testing (coverage grid overlay, guidance text) requires a desktop session.

---

## 10. Known limitations

- **No pose diversity**: only image-space coverage is computed; 3D pose diversity
  (tilt angles, distances) requires solvePnP and is deferred.
- **No solvePnP**: board 3D pose is not estimated.
- **No view selection integration**: coverage summary is informational only;
  it does not feed `select-target-observations`.
- **No detector execution**: `detect-targets-debug` is not launched from the GUI.
- **No live camera guidance**: real-time coverage is not computed.
- **No formal quality gate**: the thresholds are conservative hints, not
  calibration pass/fail criteria.
- **Image size from texture only**: sensor.yaml / camera config is not read yet;
  image dims come from the currently loaded image preview.

---

## 11. Next waves

| Wave | Goal |
|------|------|
| M6h4a | GUI detector execution hook — run detect-targets-debug from GUI, show progress |
| M6h5 | Calibration run integration — call camera-calibrate from GUI, progress display |
| M6i1 | IMU artifact contract audit — prerequisite for IMU GUI |
