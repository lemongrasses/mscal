# GUI artifact viewer (M5a–M5d)

Read-only web skeleton for inspecting **existing** mscal CLI outputs. It does
**not** run `camera-calibrate`, `detect-targets-debug`, or `imu-calibrate`.

## Supported bundle types

| Type | CLI | Production files |
|------|-----|------------------|
| **camera-calibrate** | `mscal-cli camera-calibrate` | `artifacts.yaml`, `result.yaml`, `quality.yaml`, `reprojection_report.yaml` |
| **imu-calibrate** | `mscal-cli imu-calibrate` | `artifacts.yaml`, `result.yaml`, `quality.yaml`, `diagnostics.yaml`, `allan_curve.csv`, `allan_noise_summary.csv` |

## Architecture

| Item | Decision |
|------|----------|
| Location | `apps/mscal_viewer/` — static HTML + CSS + vanilla JS |
| YAML parsing | Vendored `js-yaml` 4.1.0 |
| Local server | `tools/serve_mscal_viewer.py` |
| CSV | Client-side comma parsing (no chart library) |
| CI | `e2e_mscal_viewer_skeleton` |

## Run locally

```bash
python3 tools/serve_mscal_viewer.py
```

Open: **http://127.0.0.1:8765/apps/mscal_viewer/**

Binding is **127.0.0.1 only**.

## Loading methods

| Method | Notes |
|--------|--------|
| **Directory path** | Uses local API (auto-detects camera vs IMU) |
| **Load camera / IMU sample** | Committed bundles under `examples/artifacts/` |
| **File pickers** | Camera YAML set (partial manual load) |

### Directory API

```text
GET /api/load-artifact-bundle?dir=<path>     # auto-detect (M5d)
GET /api/load-camera-calibrate-bundle?dir=   # camera only (M5b compat)
```

**Examples:**

```text
examples/artifacts/camera_calibrate_minimal
examples/artifacts/imu_calibrate_minimal
/tmp/mscal_camera_smoke/.../calibration
/tmp/mscal_imu_smoke/...
```

### Allowlisted roots

| Root | Purpose |
|------|---------|
| `<repo>/examples/artifacts/` | Committed samples |
| `/tmp/mscal_camera_smoke/` | Camera smoke outputs |
| `/tmp/mscal_imu_smoke/` | IMU smoke outputs |
| `/tmp/mscal_cal_out/` | General calibration output |

## Camera bundle UI (M5a–M5c)

- Bundle summary, intrinsics result, quality (with reprojection metrics)
- Reprojection global summary + top-5 views
- **Reprojection views** — full sortable/filterable table (M5c)
- Row highlighting is visual-only (does not change quality status)

## IMU bundle UI (M5d)

- **IMU calibration result** — schema, sensor, sample stats, Allan metadata, per-axis N/K/B (gyro + accel), fit flags
- **IMU quality** — status badge, profile, metrics table, warnings, rejections
- **IMU diagnostics** — sample count, duration, rate, timestamp health, norm stats
- **Allan noise summary** — full `allan_noise_summary.csv` table
- **Allan curve (preview)** — row/column summary, first 10 rows, NaN tail count (no plot yet)

Camera-only sections are hidden when an IMU bundle is loaded, and vice versa.

## Intentionally not supported

- Running calibration or detection from the browser
- Allan deviation **charts** (planned M5e)
- Image display, checkerboard overlays, per-point residuals
- Remote access, authentication, upload

## Future roadmap

| Milestone | Scope |
|-----------|--------|
| M5e | Allan curve table/plot |
| Native GUI | Read-only panels in `mscal_gui` |
| Later | Image overlay, workflow runner |

## Sample data

```text
examples/artifacts/camera_calibrate_minimal/   # 6 synthetic views
examples/artifacts/imu_calibrate_minimal/    # 6-axis noise + Allan CSVs
```

## Testing

```bash
ctest --preset headless-ci -R e2e_mscal_viewer_skeleton
```
