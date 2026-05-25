# Native GUI workbench (mscal-gui)

## Role in the project

The **native C++ workbench** (`apps/mscal_gui`, libraries under `gui/`) is the
**long-term** mscal application: dataset inspection, calibration workflows,
artifact review, plots, and image overlays.

The **static web viewer** (`apps/mscal_viewer/`) is a **lightweight companion**
for quick read-only inspection of committed or local artifact bundles. It does
not replace the native GUI.

| Application | Technology | Purpose |
|-------------|------------|---------|
| `mscal-gui` | C++20, ImGui, GLFW, OpenGL3 | Long-term workbench |
| `mscal_viewer` | HTML/CSS/JS + optional Python serve script | Fast artifact report viewer |

They **coexist**. Key viewer features will eventually be reimplemented in the
native GUI; the JS viewer remains useful for CI-friendly, dependency-free checks.

## Architecture (target)

```text
apps/mscal_gui/          executable (mscal-gui)
gui/
  workbench/           shell, layout, session chrome (M5f+)
  imgui_app/           GLFW / ImGui lifecycle (future)
  panels/              IMU, camera, report panels (future)
  view_models/         read models from artifacts / core types
  widgets/             reusable controls
  renderers/           textures, plots, overlays

mscal_core/            no GUI dependencies
calibration/           solvers; no GUI
apps/mscal_cli/        batch calibration
```

GUI reads **view models** built from the same YAML/CSV artifacts the CLI writes.
GUI must not embed solver internals.

## M5f scope (this wave)

**Skeleton only:**

- Window title: **mscal Workbench**
- Menu bar: File, View, Help (placeholders)
- Left panel: Sessions / Artifacts (mock tree)
- Main panel: Welcome / Artifact Summary (mock text)
- Status bar: **Ready**
- No artifact loading, no calibration execution, no plots

## Future native features

- Artifact directory loader (camera + IMU bundles)
- Camera intrinsics / reprojection panels
- IMU Allan tables and log-log plots
- Image and checkerboard overlays
- Workflow runner (`camera-calibrate`, `imu-calibrate` from GUI)
- Multi-sensor calibration sessions

See also [`09_gui_direction.md`](09_gui_direction.md) for panel-level design.

## Build

GUI is **optional** and **off in CI** (`headless-ci` preset).

```bash
export VCPKG_ROOT=/path/to/vcpkg

cmake --preset desktop-dev
cmake --build --preset desktop-dev -j$(nproc)

./build/desktop-dev/apps/mscal_gui/mscal-gui
```

Requires: display, OpenGL, vcpkg feature `gui` (GLFW, ImGui with docking + backends).

CMake option: **`MSCAL_WITH_GUI`** (default ON in `Capabilities.cmake`, OFF in CI).
When OFF, `apps/mscal_gui` and `gui/` are not configured.

## Testing

CI does **not** launch a window. Lightweight checks:

- `e2e_native_gui_skeleton` — source files, docs, CMake wiring
- `core_include_boundary` — GUI headers stay out of `mscal_core`

Optional local smoke: run `mscal-gui` under `desktop-dev` and confirm layout.

## Related docs

- [`gui_artifact_viewer.md`](gui_artifact_viewer.md) — static JS viewer
- [`09_gui_direction.md`](09_gui_direction.md) — ImGui / panel roadmap
