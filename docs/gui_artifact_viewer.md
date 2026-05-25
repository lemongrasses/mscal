# GUI artifact viewer (M5a / M5b / M5c)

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

```text
GET /api/load-camera-calibrate-bundle?dir=<path>
```

**Examples:**

```text
examples/artifacts/camera_calibrate_minimal
/tmp/mscal_camera_smoke/camera_checkerboard_smoke_002_m4u/calibration
```

### Allowlisted roots

| Root | Purpose |
|------|---------|
| `<repo>/examples/artifacts/` | Committed sample bundles |
| `/tmp/mscal_camera_smoke/` | Local smoke-test calibration outputs |

Path traversal and paths outside these roots are **rejected**.

## Supported bundle type

**`camera-calibrate`** production outputs (four YAML files).

| File | Displayed content |
|------|-------------------|
| `artifacts.yaml` | Schema, run_id, out_dir, indexed artifact names |
| `result.yaml` | Intrinsics, distortion, image size, RMS, view/observation counts |
| `quality.yaml` | Status badge, profile, warnings, rejections, checks, `reprojection_metrics` |
| `reprojection_report.yaml` | Global summary, top-5 views, **full per-view table (M5c)** |

## Reprojection view table (M5c)

Section **Reprojection views** lists every entry in `reprojection_report.yaml` → `views[]`.

| Column | Notes |
|--------|--------|
| `#` | Row number in current sort/filter |
| `view_index` | Sortable |
| `frame_path` | Sortable; text filter (contains) |
| `timestamp_ns` | `n/a` if missing |
| `pose_ok` | Sortable; checkbox filter for failures only |
| `point_count` | Sortable |
| `rmse_px`, `mean_error_px`, `max_error_px` | Sortable; numeric min filters |
| `warnings` | Count or short summary |

**Sorting:** click a column header — first click ascending, same header toggles descending. Default: `max_error_px` descending (worst views first). Missing numeric values sort last. Raw parsed YAML is never mutated; sort uses a copy.

**Filtering (AND):**

- Frame path contains text
- `max_error_px >=` threshold
- `rmse_px >=` threshold
- `pose_ok = false` only

Shows **Showing X / Y views**. Invalid numeric filter text shows a small message and ignores that filter.

**Row highlighting (visual aid only):**

| Condition | Style |
|-----------|--------|
| `max_error_px > 3.0` | Warning background |
| `max_error_px > 5.0` | Severe background |
| `rmse_px > 2.0` | RMSE warning tint |

Highlighting does **not** change `quality.yaml` status or checks.

## Intentionally not supported

- Running calibration or detection from the browser
- Image display, checkerboard overlays, per-point residual maps
- IMU Allan artifact bundles
- Charts and plots
- Remote access, authentication, or upload

## Future roadmap

| Milestone | Scope |
|-----------|--------|
| M5d | IMU artifact bundle |
| Native GUI | Read-only panels in `mscal_gui` (ImGui) |
| Later | Image overlay, plots, workflow runner |

## Sample data

```text
examples/artifacts/camera_calibrate_minimal/
```

Synthetic **six** views (low/high max error, filterable path, `pose_ok: false`, warnings) — safe to commit.

## Testing

```bash
ctest --preset headless-ci -R e2e_mscal_viewer_skeleton
```

Manual: load sample or `/tmp/mscal_camera_smoke/.../calibration`; sort by max error; filter by frame path and thresholds.
