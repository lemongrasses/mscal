# GUI artifact viewer (M5a / M5b)

Read-only web skeleton for inspecting **existing** mscal CLI outputs. It does
**not** run `camera-calibrate`, `detect-targets-debug`, or `imu-calibrate`.

## Architecture choice

| Item | Decision |
|------|----------|
| Location | `apps/mscal_viewer/` — static HTML + CSS + vanilla JS |
| YAML parsing | Vendored `js-yaml` 4.1.0 (`apps/mscal_viewer/vendor/js-yaml.min.js`) |
| Local server | `tools/serve_mscal_viewer.py` — static files + bundle-load API (M5b) |
| C++ ImGui (`apps/mscal_gui`) | **Not used** — long-term native workbench per [`09_gui_direction.md`](09_gui_direction.md) |
| Build | No CMake target; no `node_modules`; no npm build step |
| CI | Python smoke test `e2e_mscal_viewer_skeleton` |

Rationale: no existing web frontend in the repo. The viewer stays dependency-light,
localhost-only, and does not touch `mscal_core` or calibration code.

## Run locally

From the repository root:

```bash
python3 tools/serve_mscal_viewer.py
```

Open: **http://127.0.0.1:8765/apps/mscal_viewer/**

Binding is **127.0.0.1 only** (not a production web server).

## Three ways to load a bundle

| Method | When to use |
|--------|-------------|
| **1. Load directory bundle** | Preferred when using `serve_mscal_viewer.py`. Enter a path and click **Load directory bundle**. |
| **2. Load sample bundle** | Quick demo of the committed synthetic bundle (HTTP fetch). |
| **3. Four file pickers** | Offline or when you only have individual YAML files. |

### Directory path loading (M5b)

Works **only** through `python3 tools/serve_mscal_viewer.py`.

The viewer calls:

```text
GET /api/load-camera-calibrate-bundle?dir=<path>
```

The server reads these files from the directory:

- `artifacts.yaml`
- `result.yaml`
- `quality.yaml`
- `reprojection_report.yaml`

**Examples:**

```text
examples/artifacts/camera_calibrate_minimal
/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m4u/calibration
```

### Allowlisted roots

Paths are resolved and must lie under one of:

| Root | Purpose |
|------|---------|
| `<repo>/examples/artifacts/` | Committed sample bundles |
| `/tmp/mscal_camera_smoke/` | Local smoke-test calibration outputs |

Path traversal and paths outside these roots are **rejected**. The API does not
read arbitrary filesystem locations.

## Supported bundle type

**`camera-calibrate`** production outputs (four YAML files).

| File | Displayed content |
|------|-------------------|
| `artifacts.yaml` | Schema, run_id, out_dir, indexed artifact names |
| `result.yaml` | Intrinsics, distortion, image size, RMS, view/observation counts |
| `quality.yaml` | Status badge, profile, warnings, rejections, checks, `reprojection_metrics` |
| `reprojection_report.yaml` | Global RMSE/mean/median/max, top-5 views by max and by RMSE |

## Intentionally not supported

- Running calibration or detection from the browser
- Image display, checkerboard overlays, per-point residual maps
- IMU Allan artifact bundles
- Charts and plots
- Remote access, authentication, or upload
- Loading directories without the local Python server (use file pickers instead)

## Future roadmap

| Milestone | Scope |
|-----------|--------|
| M5c | Full reprojection view table (sort/filter all views) |
| M5d | IMU artifact bundle |
| Native GUI | Read-only panels in `mscal_gui` (ImGui) |
| Later | Image overlay, plots, workflow runner |

## Sample data

```text
examples/artifacts/camera_calibrate_minimal/
```

Synthetic, three views — safe to commit.

## Testing

```bash
ctest --preset headless-ci -R e2e_mscal_viewer_skeleton
```

Manual: load `examples/artifacts/camera_calibrate_minimal` via directory path; if present, load a `/tmp/mscal_camera_smoke/.../calibration` output from a prior smoke run.
