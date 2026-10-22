# ADR-0005: GUI framework and rendering approach

**Status:** Accepted (owner, 2026-10-22: "GUI uses Qt Widgets first"). The Jetson rendering
spike is still recommended before heavy viewport work; viewports stay in a framework-independent
module so the host can change if the spike fails.
**Date:** 2026-10-22
**Deciders:** Product/project owner (user); engineering

## Context

- The baseline requires a native desktop GUI on Jetson Orin NX (Ubuntu 22.04, ARM64), operated
  locally or through an existing remote desktop. No web UI.
- The GUI has two very different halves:
  1. **Viewports:** live camera preview (Basler; e.g. 1280×1024), target corners and reprojection
     residual overlays, Allan log-log curves, LiDAR point clouds (Ouster OS1 class, up to
     ~128×2048 ≈ 262k points per scan at 10–20 Hz), and point-cloud/image overlays.
  2. **Workflow UI:** Project / Workspace / Task / Dataset management, settings editors driven by
     each algorithm's settings schema, Run history tables (sort/filter), Validation results,
     Adopt diff dialogs, constraint/provenance entry, file dialogs, export.
- Owner concern: Qt feels heavy, and might make rendering laggy. The Ouster viewer (GLFW + OpenGL)
  looks good.
- Facts checked on 2026-10-22:
  - Ouster `ouster_viz` (BSD-3) is built on GLFW + glad + OpenGL + Eigen, with custom text and
    mesh rendering. Its visual quality comes from its own GL code, not from GLFW itself.
  - The device snapshot (`device-snapshot-20261020/system/dpkg-all.txt`) shows:
    - Qt 5.15.3 Core/Widgets/OpenGL (+dev) already installed;
    - no GLFW;
    - NVIDIA L4T 3D core with X11 (desktop OpenGL), GNOME Shell on Xorg;
    - AnyDesk 8.0.4 as the remote desktop.
- The old mscal GUI (GLFW + ImGui + ImPlot) works, but its workflow state ended up in
  22 function-local static singletons, and very little of its panel code can be reused (see the
  pre-check).
- Hard rule (ADR-0004 / architecture): engine, algorithms and validation never depend on the GUI
  framework.

## Decision (proposed)

1. **Write the viewports as a framework-independent rendering module** (`viz`): OpenGL 3.3 core
   code, shaders, camera controls, and GPU buffers for point clouds, images, overlays and plots.
   It takes a GL context and input events from whatever hosts it, so it can be embedded in Qt,
   in GLFW, or run as a standalone GLFW debug viewer (the way Ouster ships its viewer).
2. **Host the application in Qt Widgets**, with viewports embedded as native OpenGL surfaces
   (`QOpenGLWindow` via `createWindowContainer`, or `QOpenGLWidget` where its single-frame
   compositing cost is acceptable).
3. **Confirm with a time-boxed spike on the real Jetson** before accepting this ADR. If Qt
   viewports miss the targets and GLFW meets them, choose Option B, with a proper state
   architecture instead of static singletons.

## Options considered

### Option A: Qt Widgets shell + custom OpenGL viewports (proposed)

| Dimension | Assessment |
|---|---|
| Complexity | Medium (moc/AUTOMOC build, Qt object model; viewport GL code is the same as B) |
| Runtime cost | Qt 5.15 is already installed on the device; tens of MB RAM; sub-second startup. Negligible on a 16 GB Orin NX. |
| Rendering performance | Same GPU/OpenGL calls as B. Qt only supplies the window, context and event loop. `QOpenGLWidget` adds one offscreen-buffer composite; `QOpenGLWindow` avoids it. |
| Workflow UI | **Strong:** model/view tables, sorting/filtering, forms, validators, dialogs, docking, undo, multi-window |
| Remote desktop (AnyDesk) | Good: redraws only when something changes, so idle screens cost almost nothing to stream |
| Licensing | LGPLv3 for Core/Gui/Widgets/OpenGL with dynamic linking. Avoid Qt Charts / Data Visualization (GPLv3 or commercial; verify). |
| Team familiarity | Lower than ImGui today |

**Pros:**
- Best fit for the project-management half of the product.
- Event-driven, so idle load stays low.
- Already present on the target device.
- Proven elsewhere for large point clouds (e.g. CloudCompare, rviz2 are Qt + OpenGL).

**Cons:**
- Steeper learning curve and heavier build.
- Mixing Qt types into non-GUI code must be prevented by review/CI.
- Plots need our own GL plot or an LGPL-compatible library.

### Option B: GLFW + Dear ImGui (+ ImPlot), with a real application state layer

| Dimension | Assessment |
|---|---|
| Complexity | Low for viewports and tools; **high** for the workflow UI (tables, forms, dialogs and state are all custom) |
| Runtime cost | Very small libraries; GLFW would need installing on the device |
| Rendering performance | Same GPU path as A. Redraws every frame by default; can be throttled (render on events). |
| Workflow UI | Weak: everything is immediate-mode, so workflow state needs a separate store/view-model layer we would have to design |
| Remote desktop (AnyDesk) | Worse by default (continuous redraw means continuous screen encoding); fine if throttled |
| Licensing | MIT |
| Team familiarity | High (current code) |

**Pros:**
- Light and fast to iterate.
- Same family as the Ouster viewer.
- Existing team experience.

**Cons:**
- Project/Run/Validation UI gets costly to build well.
- The old code shows the state-management risk.
- Limited text-input and accessibility features.

### Option C: Qt shell with ImGui drawn inside a Qt OpenGL widget (hybrid)

| Dimension | Assessment |
|---|---|
| Complexity | High (two UI paradigms, two input pipelines) |
| Benefit | Reuse of ImGui overlays and tools inside viewports |

**Rejected:** it doubles the UI stacks, for little gain once `viz` is framework-independent.

## Trade-off analysis

- **"Qt is heavy" is a runtime-cost worry that the target hardware doesn't share.** Qt 5.15 is
  already installed, and its memory/startup cost is small relative to a 16 GB Orin NX. The real
  cost of Qt is development complexity, not frame rate.
- **"Qt rendering may lag" mixes up two rendering paths.**
  - Drawing large data with `QPainter` (CPU raster) is slow. Point clouds and video drawn with
    OpenGL inside a Qt GL surface run the same shader code as a GLFW app.
  - Lag in practice comes from:
    - doing work on the UI thread (the old GUI ran calibration there through `popen`);
    - re-uploading whole buffers every frame;
    - converting images on the CPU at full camera rate.
  - All of these are design issues, independent of framework.
- **Ouster's look is reproducible in either host:**
  - point-size attenuation;
  - range/intensity colour maps in shaders;
  - structured (ring × column) uploads;
  - smooth orbit camera controls.

  Making `viz` independent of the host turns the framework choice into a choice about the
  workflow half.
- **The workflow half is where the frameworks really differ,** and it is the larger part of
  vNext (Project/Task/Run/Validation/Active). That favours Qt.
- **Uncertainty is real** (team familiarity, actual Jetson behaviour over AnyDesk), so measure
  before accepting.

## Consequences

**Easier:**
- Run-history tables, settings forms built from algorithm schemas, adopt-diff dialogs.
- Low idle load over remote desktop.
- A viewer that can be reused by a standalone debug tool.

**Harder:**
- Learning and building Qt.
- Enforcing "no Qt types below the GUI layer".
- Choosing a plot solution without Qt Charts.

**Revisit if:**
- the spike shows Qt viewport frame times or latency clearly worse than GLFW on the Jetson;
- a future device has no desktop OpenGL (only EGL/GLES);
- the team cannot sustain Qt development.

## Spike plan (1–2 days, on the Jetson, both hosts sharing the same `viz` prototype code)

| Scenario | Measure |
|---|---|
| Streaming point cloud, 262k points at 10 Hz (Hilti Ouster bag or synthetic); orbit camera | Render fps, frame-time p95, main-thread CPU, GPU load (`tegrastats`) |
| Camera preview 1280×1024 at 30 fps display (from a 75 fps source, decimated) + 1,000 corner/residual overlays | fps, texture-upload time, CPU |
| Allan log-log plot, 6 curves × 1,000 points, pan/zoom | fps, interaction latency |
| Run-history table with 1,000 rows, sort/filter | UI response time, implementation effort (hours) |
| Idle screen (nothing changing) | CPU/GPU % at idle |
| All of the above over AnyDesk | Subjective responsiveness, bandwidth |
| Startup time; resident memory | seconds; MB |

Pass targets are set by the owner before the spike runs. They are UI-performance targets, separate
from calibration tolerances.

## Action items

1. [ ] Owner sets spike pass targets (e.g. fps floor, idle CPU ceiling) and approves the spike.
2. [ ] Choose Qt 5.15 (preinstalled, matches ROS 2 Humble) or Qt 6.2 (Ubuntu 22.04 apt) for the
       spike.
3. [ ] Build the minimal `viz` prototype once; host it in Qt and in GLFW+ImGui; run the table on
       the Jetson.
4. [ ] Decide on a plot approach under Qt (own GL plot vs an LGPL-compatible library).
5. [ ] Accept or revise this ADR from the measured results, then record it in the Target
       Architecture Design.
