# Cursor Plan Mode Prompt

You are in Cursor Plan Mode.

We are creating a new project at:

```text
/home/point001/lemongrass/mscal
```

This is a new product, not a continuation of the Kalibr fork.

The existing repository:

```text
/home/point001/lemongrass/kalibr
```

is read-only reference material. You may inspect it to understand existing calibration algorithms, testdata, AprilGrid behavior, CMake patterns, and validation examples, but do not modify it unless explicitly instructed.

First, read the project documents in this new repo:

```text
docs/01_product_charter.md
docs/02_architecture_principles.md
docs/03_reference_kalibr_boundary.md
docs/04_backend_policy.md
docs/05_roadmap.md
docs/06_phase1_requirements.md
docs/07_imu_calibration_design.md
docs/08_camera_intrinsics_design.md
docs/09_gui_direction.md
docs/10_data_formats.md
docs/11_testing_strategy.md
docs/12_licensing_policy.md
docs/13_initial_repo_layout.md
docs/14_version_control_policy.md
```

Your task is not to implement code yet.

Your task is to produce a complete architecture and implementation plan for `mscal` Phase 1.

## Phase 1 target

Single-sensor calibration workbench with CLI + GUI.

Phase 1 must include:

1. IMU calibration
   - IMU CSV adapter
   - timestamp diagnostics
   - raw gyro / accel time-series
   - Allan variance / Allan deviation
   - noise model fitting
   - imu_noise.yaml export
   - GUI plots and interaction

2. Camera intrinsic calibration
   - image dataset adapter
   - camera model abstraction
   - target detector abstraction
   - checkerboard
   - AprilGrid
   - ArUco / ChArUco
   - target observation model
   - OpenCV intrinsics backend
   - quality report
   - GUI image viewer, feature overlay, reprojection overlay, coverage heatmap

3. CLI
   - mscal-cli inspect-dataset
   - mscal-cli imu-calibrate
   - mscal-cli camera-calibrate

4. GUI
   - ImGui + GLFW + OpenGL
   - IMU panel
   - camera calibration panel
   - image viewer
   - plot widgets
   - report viewer

5. Architecture
   - clean mscal_core
   - no Kalibr-specific public types in core
   - backend adapter interfaces
   - target detector plugin-style interface
   - report schema
   - test strategy

## Required output

Produce:

1. Proposed repository layout.
2. Core module design.
3. IMU calibration module design.
4. Camera calibration module design.
5. Target detection architecture.
6. GUI architecture.
7. CLI architecture.
8. Backend policy.
9. What to inspect or reuse from the old Kalibr fork.
10. What must stay out of core.
11. Third-party dependency plan.
12. Licensing risk notes.
13. Milestone breakdown.
14. First implementation wave.
15. Risks and open questions.

## Hard constraints

Do not write code yet.

Do not copy Kalibr code into mscal core.

Do not plan full multi-sensor extrinsic calibration as Phase 1.

Kalibr is a backend/reference, not the product boundary.

The first product milestone is:

```text
IMU calibration + Camera intrinsics + GUI workbench
```

not full-rig calibration.


## Version control requirements

Before proposing implementation waves, include a Git workflow for each wave.

The agent must:

1. Check `git status --short`.
2. Create a dedicated branch before editing.
3. Avoid modifying `/home/point001/lemongrass/kalibr` unless explicitly approved.
4. Avoid committing build artifacts or large datasets.
5. Commit completed work after tests pass.
6. Report branch name, commit hash, files changed, and tests run.

Do not assume Cursor will automatically commit or branch.
Make version control steps explicit in every implementation wave.
