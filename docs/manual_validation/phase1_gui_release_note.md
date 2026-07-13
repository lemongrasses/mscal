# Phase 1 release note — Camera + IMU native GUI

| Field | Value |
|-------|-------|
| Date | 2026-07-14 |
| Head commit | `239a1a5` (`wave/phase1-m6j10-imu-raw-preview-scaling`) |
| Integration base | `main` @ `9d08028` |
| Status | **Phase 1 complete — ready for integration review** |

This is the consolidated Phase 1 release note. It supersedes the scope of the
earlier CLI-only
[camera calibration Phase 1 release note](camera_calibration_phase1_release_note.md),
which remains accurate for the camera **CLI** pipeline but predates all GUI work
(M6g–M6j).

Prepared by wave M6j11; see
[M6j11 release preparation](runs/m6j11_phase1_release_preparation.md) for the
full validation matrix and integration strategy.

---

## 1. What Phase 1 delivers

Phase 1 is a **monocular camera intrinsics + IMU Allan-variance** calibration
workbench: a CLI pipeline plus a native GUI (`mscal-gui`) that drives it
end-to-end and reviews the results.

### Camera workflow

Dataset inspection → target detection → observation selection → calibration →
artifact review, driven from the GUI:

- Data sources: `image_folder` and `euroc_camera` adapters, with image preview.
- Targets: checkerboard (`opencv_checkerboard`) and AprilGrid (`apriltag`), with
  Kalibr-style target-config YAML.
- Sensor / target config inference and pickers.
- Detected-corner overlay and a 3x3 image-space coverage guidance grid.
- One-click **Selection + Calibration** (`select-target-observations` then
  `camera-calibrate`), producing the six-file artifact bundle
  (`artifacts.yaml`, `result.yaml`, `quality.yaml`, `reprojection_report.yaml`,
  `reprojection_residuals.yaml`, `calibration_report.md`), auto-loaded into
  Artifact Review on success.

### IMU workflow

CSV load → raw six-axis preview → Allan calibration → Allan/noise review:

- IMU CSV and EuRoC IMU adapters, with a dataset summary (rate, gaps,
  duplicates, non-finite counts).
- Raw six-axis preview with a **Shared / Per-axis** accelerometer scale toggle
  (M6j10 — see below).
- `imu-calibrate` execution hook producing the normalized eight-file Allan
  bundle (`calibration_type: imu_allan`, `sensor_id`).
- Gyro/accel Allan-deviation plots (log-log) and a noise summary table.

### Artifact Review

Loads any Phase 1 artifact bundle (camera or IMU), showing status badges,
intrinsics, distortion, quality-gate results with warnings, residuals, and the
Markdown calibration report. Session files (`mscal.gui_session.v1`) load and save
review references and UI preferences.

### Reports / Export

Summarizes the Camera and IMU bundles of the current session side by side and
exports a lightweight package — `unified_calibration_manifest.yaml` (schema
`mscal.unified_calibration_summary.v1`) and `unified_calibration_summary.md` —
referencing existing artifact paths without copying data files.

### Fixed-layout GUI shell

Fixed left sidebar over five pages (Home, Camera, IMU, Artifact Review,
Reports / Export). `active_mode` is the single source of truth and `pending_mode`
is one-shot, which removed the earlier tab-switch flicker. No docking, no
floating panels, no `imgui.ini`.

### Native path picker and path safety

Every workflow path row has an editable field, a **Browse…** button backed by
native open-file / save-file / folder dialogs (NFD-Extended over the XDG desktop
portal), and — for outputs — **Use Default**. A leading `~` expands to `$HOME`
on commit, which fixed the original defect where typing `~/…` created a literal
repo-local `./~` directory. Per-row status text reports `File found`,
`Folder found`, `Will be created`, `Missing`, `Wrong file type`, or
`Permission error`. When native dialogs are unavailable the Browse button
renders disabled with an explanatory tooltip and manual entry still works.

### Visual polish and responsive layout

A shared UI helper layer supplies consistent typography, spacing, cards,
buttons, tooltips, and text-based status badges (never color-only). Blocked
actions explain their prerequisites. Glyphs are restricted to the font-safe
range, so no `?` boxes appear. Deterministic narrow-viewport thresholds stack
multi-column pages into a single usable column, and long paths clip with
full-value tooltips.

### Per-axis accelerometer preview scaling (M6j10)

With gravity on one axis (`az ≈ 9.8 m/s²` while `ax, ay ≈ ±0.04 m/s²`), the
shared auto-fit y-axis pinned every accelerometer trace to the plot edges and the
plot looked empty. The **Accel scale: Shared / Per-axis** toggle renders three
stacked sub-plots with independent auto-fit y-ranges and a linked time axis.
It is **visualization only** — raw values are plotted unmodified and gravity is
never removed. Default remains `Shared` (legacy behavior).

---

## 2. Explicitly out of scope (Phase 1)

- Stereo / multi-camera calibration.
- Camera–IMU extrinsic calibration.
- LiDAR–camera calibration; ROS bag ingestion.
- Live camera or IMU streaming.
- Asynchronous execution: detector, camera-calibrate, and imu-calibrate runs are
  **blocking** — the GUI waits for the subprocess. No progress bar, no cancel, no
  one-click "Run All".
- Full visual-inertial calibration; solver priors from `sensor.yaml`.
- Persistent workflow run state (session files store review references and UI
  preferences only).
- Image-file resolution auto-detection (supply dimensions explicitly or via
  `--camera-config`).

---

## 3. Validation summary

| Area | Result |
|------|--------|
| `desktop-dev` full suite | **101/101 passed** |
| `system-deps` full suite | **85/85 passed** |
| `scripts/check_env.sh` | 14 OK, 0 FAIL |
| Real X11 GUI validation | performed on display `:0` |
| Native open / save / folder dialogs | validated interactively; all cases pass |
| Normal + narrow viewports | all five pages render at 1280x800 and 640x900 |
| Camera EuRoC calibration | 2376 frames → 1740 detections → RMS 0.6111 px |
| IMU calibration + Allan artifacts | 8192 rows @ 100 Hz → eight-file bundle |
| Unified export | manifest + summary written, schema-consistent |

Full evidence and per-case detail:
[M6j11 release preparation](runs/m6j11_phase1_release_preparation.md),
[M6j9 final validation](runs/m6j9_phase1_gui_final_validation.md).

---

## 4. Integration

`main` (`9d08028`) is a **direct ancestor** of `239a1a5` and is 0 commits ahead,
so Phase 1 integrates as a **fast-forward** — no rebase, squash, or conflict
resolution is required. See
[M6j11 §6](runs/m6j11_phase1_release_preparation.md) for the recommended merge /
pull-request strategy.

No merge, push, rebase, or tag has been performed.
