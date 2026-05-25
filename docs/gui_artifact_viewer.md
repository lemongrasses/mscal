# GUI artifact viewer (M5a)

Read-only web skeleton for inspecting **existing** mscal CLI outputs. It does
**not** run `camera-calibrate`, `detect-targets-debug`, or `imu-calibrate`.

## Architecture choice

| Item | Decision |
|------|----------|
| Location | `apps/mscal_viewer/` — static HTML + CSS + vanilla JS |
| YAML parsing | Vendored `js-yaml` 4.1.0 (`apps/mscal_viewer/vendor/js-yaml.min.js`) |
| C++ ImGui (`apps/mscal_gui`) | **Not used** in M5a — remains the long-term native workbench per [`09_gui_direction.md`](09_gui_direction.md) |
| Build | No CMake target; no `node_modules`; no npm build step |
| CI | Python smoke test `e2e_mscal_viewer_skeleton` |

Rationale: the repo has no existing web frontend (`package.json` absent).
A static viewer is dependency-light, easy to review, and does not touch
`mscal_core` or calibration code.

## Run locally

From the repository root:

```bash
python3 tools/serve_mscal_viewer.py
```

Open: **http://127.0.0.1:8765/apps/mscal_viewer/**

Click **Load sample bundle** to load the committed synthetic bundle under
`examples/artifacts/camera_calibrate_minimal/`.

To inspect a real `camera-calibrate` output directory (e.g. under `/tmp`):

1. Use the four file pickers (`result.yaml`, `quality.yaml`,
   `reprojection_report.yaml`, `artifacts.yaml`).
2. Do not commit generated outputs into the repo.

## M5a supported bundle

**Type:** `camera-calibrate` production outputs

| File | Displayed content |
|------|-------------------|
| `artifacts.yaml` | Schema, run_id, out_dir, indexed artifact names |
| `result.yaml` | Intrinsics, distortion, image size, RMS, view/observation counts |
| `quality.yaml` | Status badge, profile, warnings, rejections, checks, `reprojection_metrics` if present |
| `reprojection_report.yaml` | Global RMSE/mean/median/max, top-5 views by max and by RMSE |

Optional blocks (e.g. missing `reprojection_metrics`) show **not available** without crashing.

## M5a intentionally not supported

- Running calibration or detection from the browser
- Image display, checkerboard overlays, per-point residual maps
- IMU Allan artifact bundles
- Drag-and-drop folder upload (file pickers only)
- Charts and plots
- Loading arbitrary directories via path text field (use file pickers or HTTP paths when served)

## Future roadmap

| Milestone | Scope |
|-----------|--------|
| M5b | Load real `/tmp` bundles via path or improved file API |
| M5c | Full view table for reprojection (all views, sort/filter) |
| M5d | IMU artifact bundle (`result`, `quality`, Allan CSV summaries) |
| Native GUI | Integrate read-only panels into `mscal_gui` (ImGui) sharing the same logical model |
| Later | Image/corner overlay, reprojection plots, workflow runner |

## Sample data

Committed synthetic bundle (safe to version):

```text
examples/artifacts/camera_calibrate_minimal/
  artifacts.yaml
  result.yaml
  quality.yaml
  reprojection_report.yaml
```

Values are shape-compatible with smoke_002 but use only **three** example views.

## Testing

```bash
ctest --preset headless-ci -R e2e_mscal_viewer_skeleton
```

Manual: load sample bundle after `serve_mscal_viewer.py` and confirm all five sections render.
