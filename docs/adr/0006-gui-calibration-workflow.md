# ADR-0006: GUI calibration workflow — capture window first

**Status:** Accepted (engineering; owner direction 2026-10-23: "shift the focus to the GUI and the
complete user calibration workflow"; after the PinkWink video the owner described a ROS
`camera_calibration`-style window and agreed that replay of recorded data comes first).
**Date:** 2026-10-23
**Deciders:** Product/project owner (direction), engineering (details)

## Context

- The GUI (ADR-0005, Qt Widgets) covers every function through four tool tabs: Status, Sensors &
  datasets, Tasks & runs, History. It is complete but organised around records, not around the job a
  user does on a rig; it shows result images only after a run.
- The owner's reference: ROS `camera_calibration` — the camera stream with the detected board drawn,
  X / Y / Size / Skew coverage bars that fill as the board is moved, then CALIBRATE.
- The first rig: Jetson Orin NX, Basler camera, OpenRTK330 IMU; LiDAR later. Operating sensors needs
  owner approval (AGENTS.md); recorded data does not.
- Engine rules: GUI and CLI call the same engine; no Qt/OpenCV types in engine public headers; runs
  reproducible from their recorded inputs and settings.

## The user's journey (one rig)

| step | record | mscal | review | then |
|---|---|---|---|---|
| 1 IMU noise | IMU at rest, ≥ 1 h | `imu_noise` | Allan plot, N/K/B | validate, adopt |
| 2 camera intrinsics | board moved over the whole image, tilted, near and far | **capture window**: frames, overlay, coverage, accept → `camera_intrinsics` | RMS, residuals, coverage | validate, adopt |
| 3 camera–IMU | board static, rig rotated about every axis, 60 s | `camera_imu` (uses Active intrinsics) | rate alignment, halves | validate, adopt |
| 4 LiDAR–camera / LiDAR–IMU | boards at several distances / rotation about every axis | as above | overlay, trajectory | validate, adopt |
| 5 export | — | export of the Active set | report | — |

Dependencies (intrinsics before camera–IMU and LiDAR–camera) are already declared by the algorithms
(inputs); the GUI shows them as order and as "stale" when an upstream Active result changes.

## Decision

1. **First deliverable: a camera-intrinsics capture window over replayed data** (vertical slice):
   frame view with the detected corners drawn on it; X / Y / Size / Skew coverage bars filling as
   frames are accepted (ROS semantics: a frame is accepted automatically when its board parameters
   differ enough from the accepted ones, or by the user); accept / reject per frame; play / pause /
   step; **Calibrate** creates and runs the task with exactly the accepted frames; the result with
   Validate and Adopt follows. Shown to the owner over AnyDesk before the pattern is generalised.
2. **Engine owns the logic** (`engine::CaptureSession`, plain types in its header): frame source
   (replay of a dataset image stream), detection, per-frame board parameters, coverage, the acceptance
   rule, and the task settings it produces. The GUI only draws and forwards clicks, so the CLI can
   report the same numbers.
3. **Accepted frames are recorded in the task** as the `camera_intrinsics` setting `frames` (list of
   image paths relative to the dataset root). The algorithm uses exactly those frames when the list is
   non-empty (algorithm version bump); empty keeps today's evenly spread selection. Runs stay
   reproducible from the task revision.
4. **Replay only in this phase.** Live sources (ROS 2 topics, Basler pylon) come later and need the
   owner's approval because they operate hardware; the session's frame source is an interface so they
   can be added without changing the window.
5. **Afterwards, in this order:** a workflow view (per calibration slot: missing / Active / stale /
   not validated, with a next-step button opening a pre-filled task); then evidence viewers per kind
   (residuals, LiDAR overlay, IMU alignment, LiDAR trajectory). No new algorithms in this phase.

## Consequences

- One complete, usable intrinsics flow on recorded data (EuRoC or the owner's camera) is the success
  criterion, not polish of every page.
- Coverage numbers become part of the engine (testable without Qt).
- Verification: offscreen widget tests check wiring; offscreen screenshots (`QWidget::grab()`) are
  inspected and reported as exactly that; the owner's AnyDesk review is the visual acceptance.
