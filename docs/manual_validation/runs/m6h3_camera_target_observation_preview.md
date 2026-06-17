# M6h3 — Camera target observation preview and overlay

| Field | Value |
|-------|-------|
| Date | 2026-06-18 |
| Branch | `wave/phase1-m6h3-camera-target-observation-preview` |
| Base | `wave/phase1-m6h2-camera-data-source-image-preview` (`ca2700e`) |
| Status | **Done** — target observation panel committed |

Related:
[M6h2 camera data source](m6h2_camera_data_source_image_preview.md),
[M6h1 session shell](m6h1_native_gui_session_shell.md),
[native GUI workbench](../../native_gui_workbench.md),
[calibration workflow design](../../native_gui_calibration_workflow_design.md).

---

## 1. Scope

Add target observation loading and overlay preview to the Camera Calibration
mode, on top of the M6h2 data source panel:

- load a `target_observations.yaml` file (schema: `mscal.target_observations.v1`)
- associate observations with preview frames by filename basename
- draw detected corners / tags over the selected image preview
- show per-frame detection status and summary counts
- checkerboard and AprilGrid both supported

Detection is NOT executed from the GUI in this wave. The user loads a
`target_observations.yaml` file produced externally by `detect-targets-debug`.

---

## 2. How to load a camera dataset

1. Launch: `./build/desktop-dev/apps/mscal_gui/mscal-gui`
2. Navigate to **Camera Calibration** in the sidebar.
3. Under **Data Source**, choose source type and path.
4. Click **Scan / Load Dataset**.
5. Verify dataset summary and image preview.

---

## 3. How to load target_observations.yaml

1. After loading a camera dataset (step above):
2. Scroll to the **Target Observations** section.
3. Enter the path to `target_observations.yaml` in the observations path field.
4. Click **Load Observations**.
5. The **Observation Summary** section shows:
   - target type
   - total views
   - frames with detections
   - frames without detections
   - total observations

The file must follow `schema: mscal.target_observations.v1`.
Use `detect-targets-debug` to produce the file from a camera dataset.

---

## 4. Observation association behavior

Observations are associated with preview frames by **filename basename**:

- `frame_path` from each observation entry is extracted to its basename
  (e.g., `/datasets/cam0/data/1403709902351000000.png` → `1403709902351000000.png`).
- The currently selected frame's full path basename is looked up in this index.
- If a match is found: the frame is marked as **Detected** and corner count shown.
- If no match: the frame shows **No detection**.
- If the observation file has no recognizable basenames: the panel shows
  "Observations loaded, but could not associate with current frame list."

Index-based fallback is not implemented in this wave (basenames are strongly
preferred and always used by `detect-targets-debug`).

---

## 5. Overlay behavior

When observations are loaded and a frame is selected:

- `draw_target_obs_frame_overlay()` is called after `ImGui::Image()`.
- `ImGui::GetItemRectMin/Max()` captures the image screen rect.
- `map_image_pixel_to_display()` maps original image pixel coordinates to
  screen coordinates using the displayed image rect.
- Corners/tags are drawn as filled circles via `ImDrawList::AddCircleFilled()`.
- **Show points** checkbox controls whether markers appear.
- **Show labels** checkbox controls whether corner ID text appears beside markers.

---

## 6. Checkerboard label behavior

- Target type `checkerboard`: corner IDs are numeric (`0`, `1`, ...).
- Uses the same `draw_camera_corner_overlay()` helper as the Artifact Review
  overlay (M6d1).
- Numeric IDs shown when **Show labels** is enabled.

---

## 7. AprilGrid label behavior

- Target type `aprilgrid`: corner IDs use tag-aware labels when `target_config`
  supplies `aprilgrid_tag_rows` / `aprilgrid_tag_cols` in the YAML.
- Label format: `t<tag_id> r<tag_row>c<tag_col> <TL|TR|BR|BL>`
  (e.g., `t0 r0c0 TL`).
- Produced by `aprilgrid_corner_label()` (M6d2) already used in Artifact Review.
- Falls back to numeric label if `target_config` is absent.
- AprilGrid label config (tag_rows × tag_cols) shown in Observation Summary.

---

## 8. Summary fields

The **Observation Summary** section shows:

| Field | Source |
|-------|--------|
| Target type | `target_type` from YAML |
| Total views | `frame_count` from YAML header |
| Frames with detections | `len(observations)` where `success=true` |
| Frames no detection | `frame_count - frames_with_detections` |
| Total observations | successful frame count (= frames with non-empty corners) |
| AprilGrid grid | `tag_rows × tag_cols` from `target_config` (aprilgrid only) |

The **Selected Frame** section shows:

| Status | Condition |
|--------|-----------|
| Detected (green) | Basename match found in loaded observations |
| No detection (red) | No basename match; observation table has entries |
| Association unavailable (yellow) | No basename entries could be built |

**show_points** and **show_labels** checkboxes control overlay rendering.

---

## 9. Manual validation steps

### With committed fixtures (no EuRoC data required)

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --camera-data-source tests/fixtures/images/aprilgrid_synthetic \
  --camera-data-source-format image_folder \
  --target-observations tests/fixtures/target_observations/aprilgrid_synthetic.yaml \
  --smoke-exit-after-target-load
```

Expected: `smoke-exit-after-target-load: ok (frames=9 obs=9 target=aprilgrid)`

```bash
./build/desktop-dev/apps/mscal_gui/mscal-gui \
  --target-observations tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml \
  --smoke-exit-after-target-load
```

Expected: `smoke-exit-after-target-load: ok (frames=8 obs=8 target=checkerboard)`

### With real EuRoC data (manual only, do not commit paths)

```bash
# Generate observations first (external step):
mscal detect-targets-debug \
  --images $DATASET_ROOT/cam_checkerboard/mav0/cam0 \
  --image-format euroc_camera \
  --target-config tests/fixtures/target_configs/checkerboard_7x10.yaml \
  --output-dir /tmp/mscal_m6h3_check

# Then launch GUI:
./build/desktop-dev/apps/mscal_gui/mscal-gui
```

1. Go to **Camera Calibration**.
2. Load data source: `$DATASET_ROOT/cam_checkerboard/mav0/cam0` (EuRoC Camera).
3. Click **Scan / Load Dataset** → expect ~1450 frames.
4. Under **Target Observations**, enter `/tmp/mscal_m6h3_check/target_observations.yaml`.
5. Click **Load Observations**.
6. Move the frame slider.
7. Confirm corner markers appear on detected frames.
8. Confirm no crash on frames without detections.
9. Toggle **Show labels** to see numeric corner IDs.
10. Try `aprilgrid` dataset + observations; confirm tag-aware labels.

```bash
# AprilGrid:
mscal detect-targets-debug \
  --images $DATASET_ROOT/cam_april/mav0/cam0 \
  --image-format euroc_camera \
  --target-config tests/fixtures/target_configs/aprilgrid_3x3.yaml \
  --output-dir /tmp/mscal_m6h3_april
```

---

## 10. Headless smoke results

```
--smoke-exit: ok                                              PASS
--open-artifacts checkerboard --smoke-exit-after-load: ok     PASS
--camera-data-source image_folder --smoke-exit-after-camera-load: ok (4 frames)  PASS
--camera-data-source euroc_camera --smoke-exit-after-camera-load: ok (3 frames)  PASS
--target-observations checkerboard --smoke-exit-after-target-load: ok (8 frames) PASS
--target-observations aprilgrid --smoke-exit-after-target-load: ok (9 frames)    PASS
```

---

## 11. Manual visual validation note

Interactive visual validation requires X11 or Xvfb with OpenGL.
This host uses SSH without OpenGL-capable X forwarding.

Headless smoke validates:
- `target_observations.yaml` YAML parsing (checkerboard + aprilgrid fixtures).
- `frames_with_observations` count from parsed document.
- Existing artifact review + camera dataset scan unchanged.

Full interactive testing (overlay rendering, label display) requires a desktop
session. Key visual checks: corner circles appear on detected frames, no crash
on un-detected frames, AprilGrid labels show `t<id> r<row>c<col>` format.

---

## 12. Known limitations

- **GUI does not run detect-targets-debug**: the user must supply a
  `target_observations.yaml` produced externally. GUI execution hook is M6h4a.
- **No target-config picker**: the target type is inferred from the loaded YAML.
- **No coverage guidance**: image-space coverage heatmap is M6h4.
- **No calibration run**: `camera-calibrate` is not launched from the GUI (M6h5).
- **No live camera**: real-time data sources are deferred beyond Phase 1.
- **Basename association only**: frame_index fallback not implemented.
  If the observations file uses paths whose basenames do not match the loaded
  dataset filenames, the overlay will not appear (shows the warning instead).
- **No previous/next detected navigation buttons** (optional, deferred to M6h4+).

---

## 13. Next waves

| Wave | Goal |
|------|------|
| M6h4 | Coverage guidance — image-space coverage heatmap, selected-view diversity hints |
| M6h4a | GUI detector execution hook — run detect-targets-debug from the GUI |
| M6h5 | Calibration run integration — call camera-calibrate from GUI, progress display |
| M6i1 | IMU artifact contract audit — prerequisite for IMU GUI |
