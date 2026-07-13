# M7b — Single-camera dataset preflight quality assessment

- Wave: M7b
- Branch: `wave/m7b-single-camera-dataset-preflight-quality`
- Base: `wave/m7a-single-camera-quality-diagnostics` @ `1ae1699`
- Date: 2026-07-14

## Scope

Deterministic, advisory-only pre-calibration assessment of single-camera
datasets, computed from already-detected target observations (and optional
image files for sharpness). Nothing feeds back into detection, observation
selection, solving, or the post-calibration quality gate, and no frame is
ever removed, reordered, or deselected.

## Metrics and formulas

Core module: `calibration/camera_intrinsics/camera_dataset_preflight.{hpp,cpp}`
(all constants and rules live there; summary below).

Per detected view with points `p_i = (x_i, y_i)` in a `W x H` image:

- `centroid_x_norm = mean(x_i) / W`, `centroid_y_norm = mean(y_i) / H`.
- `bbox_area_ratio = (max_x - min_x)(max_y - min_y) / (W * H)` — target
  distance / scale proxy.
- `orientation_deg` — principal-axis angle of the 2D point covariance,
  `0.5 * atan2(2 * s_xy, s_xx - s_yy)`, folded into [-90, 90).
- `aspect_ratio = sqrt(lambda_max / lambda_min)` of the covariance (>= 1) —
  foreshortening / tilt proxy.
- coverage cells: 3x3 image grid (same layout as the M6h4 coverage guidance);
  a cell is touched when any point falls inside it (far-edge points clamp to
  the last cell).

These are **image-space proxies**: no 3D pose is estimated, and the artifacts
and GUI label them as such.

Aggregates over detected views:

- `detection_ratio = detected_view_count / total_input_frame_count` (header
  `frame_count` of the observations file; falls back to the loaded dataset
  size, then to the view count).
- observation-count distribution: min / median / max points per view.
- coverage: union of per-view cells; center = middle cell, edges = the 4
  side-middle cells, corners = the 4 corner cells.
- `centroid_spread_norm` — RMS distance of view centroids from their mean.
- scale diversity: occupied `floor(log2(bbox_area_ratio))` bins (ratios below
  2^-20 share the lowest bin).
- orientation diversity: occupied 30-degree bins of `orientation_deg`
  (6 bins).
- redundancy (greedy, ascending view order): a view is a candidate when an
  earlier non-candidate view is within centroid distance < 0.05 (normalized),
  `|log2(area_a / area_b)| < 0.25`, and orientation difference < 10 degrees
  (computed on the 180-degree circle). Candidates are only flagged.
- sharpness (optional): variance-of-Laplacian
  (`backends/opencv_detectors/image_sharpness`), computed by
  `camera-calibrate` only for views whose `frame_path` exists and decodes;
  unit-free, no absolute threshold, reported as min / median.

## Advisory thresholds

| finding | warn | insufficient |
|---|---|---|
| detected views | < 10 | < 5 |
| detection ratio | < 0.5 | < 0.3 |
| covered 3x3 cells | < 7 | < 4 |
| scale bins | < 2 | - |
| orientation bins | < 2 (and median aspect < 1.1) | - |
| redundancy ratio | > 0.5 | - |
| centroid spread | < 0.10 | - |

Plus explicit findings for uncovered center / corner cells and for the
image-size-unknown fallback. Readiness classification (advisory only, never
replaces or modifies the post-calibration quality gate): `insufficient` when
any insufficient threshold trips, else `caution` when any finding exists,
else `ready`. Boundary semantics are strict (`<`, `>`), covered by unit
tests.

## Fallbacks / interpretation limitations

- `image_width/height == 0` (e.g. no image loaded in the GUI yet): geometric
  metrics are unavailable; counts and detection ratio still work; a finding
  says so. Views with < 2 points also skip geometry.
- The observations file stores only successful detections; when the header
  `frame_count` is missing, the detection ratio degrades to views/views = 1.
- Orientation/aspect cannot distinguish target rotation from camera roll and
  under-estimate tilt for near-frontal views — they are diversity proxies,
  not pose measurements.
- Sharpness is comparable only within one dataset; missing/undecodable images
  simply leave the column empty.

## Artifacts

`camera-calibrate` now additionally writes (optional, backward-compatible,
indexed as `dataset_quality_summary` / `dataset_view_quality`):

- `dataset_quality_summary.yaml` — schema
  `mscal.camera_dataset_preflight.v1`, `advisory_only: true`, counts,
  detection ratio, observation-count distribution, coverage block, centroid
  distribution, scale distribution, orientation diversity (with the
  image-space-proxy note), redundancy block ("no views are removed or
  deselected"), sharpness block, findings, readiness (with the
  does-not-replace-the-quality-gate note).
- `dataset_view_quality.csv` — one row per input view (detected or not):
  view_index, frame_path, timestamp_ns, detected, observation_count,
  normalized centroid, bbox_area_ratio, orientation_deg, aspect_ratio,
  coverage_cell_count, sharpness, redundancy_candidate, redundant_with_view,
  advisory notes. Unavailable fields are empty.

`calibration_report.md` gains a `## Dataset Preflight` section (readiness,
counts, coverage/diversity/redundancy, advisory findings; explicit
unavailable text otherwise). Existing artifact names, schemas, exit codes,
and gate semantics are unchanged; M7a outputs are byte-identical.

## GUI workflow

- **Camera Calibration page** — new "Dataset Preflight" section directly
  below Coverage Guidance (which is preserved unchanged): readiness pill
  badge (green/yellow/red), detected/ratio/points/coverage/diversity/
  redundancy key-values, advisory recommendations, and the image-space-proxy
  disclaimer. Recomputed only when the loaded observations or preview image
  size change. Shows "Dataset diagnostics unavailable (no target observations
  loaded)" until observations are loaded; geometry metrics appear once an
  image preview provides dimensions (same behavior as coverage guidance).
- **Artifact Review** — new "Dataset preflight" section (after Quality)
  showing readiness badge, metric table, and findings from
  `dataset_quality_summary.yaml`; legacy bundles show "Dataset diagnostics
  unavailable (bundle has no dataset_quality_summary.yaml)".
- `--target-observations <path>` without a smoke-exit flag now preloads the
  observations for interactive/screenshot runs (mirrors `--imu-data-source`,
  M6j10 precedent). Headless smoke contracts unchanged.

### Bounded Artifact Review layout fix

The M7a-documented issue — scrolling tables with `outer_size.y == 0`
(Quality Gate Decisions, Top Views, M7a worst-views) stretched to the child
bottom and hid every section below — blocked access to the new preflight
section. Fixed with `ui_util bounded_table_height()`: those three tables now
get ScrollY plus a height fitting up to 12 rows. Verified in a tall Xvfb
capture: the full panel (result → intrinsics → quality → dataset preflight →
reprojection metrics → M7a diagnostics → top views → report preview → views
table → overlays) renders end to end. No other layout changes.

## Automated validation

- `bash scripts/check_env.sh` — 14 OK / 0 WARN / 0 FAIL.
- `cmake --build build/desktop-dev` — clean.
- New tests: `unit_camera_dataset_preflight` (geometry, orientation proxy,
  counts/ratio, coverage incl. center/edge/corner, redundancy incl. boundary
  `ratio == 0.5`, threshold boundaries at exactly 5 views / ratio 0.3,
  missing-image-size fallback, observations-only operation, sharpness
  plumbing, CSV/YAML determinism and content, input preserved in order —
  no rejection), `unit_opencv_image_sharpness` (sharp > blurred, determinism,
  missing/undecodable files), `e2e_native_gui_camera_dataset_preflight`
  (source/doc checks incl. legacy bundles free of M7b artifacts).
- Extended: `unit_artifact_bundle_loader` (modern parse, legacy unavailable,
  malformed degrades to warning), `unit_artifact_residual_discovery`
  (4 required + 6 optional files; M7a/M7b files absent-and-optional in the
  legacy example), `unit_camera_calibration_report_markdown` (preflight
  section present/absent), `e2e_camera_calibrate` (10-file output set,
  9 artifact keys, dataset summary/CSV content checks).
- Full `ctest --test-dir build/desktop-dev` — 106/106 (was 103/103; +3 new
  tests).
- `bash scripts/build_and_test.sh system-deps` — 90/90 (was 87/87).
- Output stability: `result.yaml`, `quality.yaml`, `reprojection_report.yaml`,
  `reprojection_residuals.yaml`, `view_quality.csv`, `quality_summary.yaml`
  byte-identical before vs after for the checkerboard and aprilgrid synthetic
  fixtures; `select-target-observations` selected `target_observations.yaml`
  byte-identical (report/index differ only in the embedded absolute output
  directory paths of the two runs). Exit codes unchanged.

(The counts above are the values observed on this run.)

## Xvfb inspection (screenshots kept outside the repository)

- Camera page, observations preloaded, no image (weak/incomplete case):
  caution badge, detected 8/8 (ratio 1.00), points 560, coverage
  "n/a (image size unknown)", advisory recommendations, proxy disclaimer.
- Artifact Review, freshly generated bundle: caution badge with full metric
  table (coverage 4/9, 1/4 corners, 2 scale / 2 orientation bins, 0
  redundant) and four advisory findings; file list shows both new artifacts
  present; report headings include "## Dataset Preflight"; entire panel
  reachable top-to-bottom (layout fix).
- Artifact Review, scratch bundle edited to a clean summary: green "ready"
  badge with "No dataset findings."
- Legacy `camera_calibrate_minimal`: "Dataset diagnostics unavailable
  (bundle has no dataset_quality_summary.yaml)."; all other sections render.
- Narrow viewport (640px): sections stack in one column, recommendation
  bullets and the proxy disclaimer wrap, no horizontal overflow.

## Known limitations

- The Camera-page geometry metrics require an image preview for dimensions
  (inherited from coverage guidance); a future wave could take dimensions
  from the sensor.yaml config instead.
- Sharpness is only computed in the CLI (per-view image loads are too costly
  in the GUI render loop) and only when frame paths resolve on this machine.
- Redundancy is a greedy image-space similarity heuristic; it cannot detect
  temporally interleaved near-duplicates that differ in appearance only.
- Readiness thresholds are conservative heuristics for handheld target
  datasets; they are advisory and deliberately not configurable in this wave.
