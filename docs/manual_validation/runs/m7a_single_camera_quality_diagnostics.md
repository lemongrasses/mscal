# M7a — Single-camera calibration quality diagnostics

- Wave: M7a
- Branch: `wave/m7a-single-camera-quality-diagnostics`
- Base: `main` @ `c7059e6` (Phase 1 release baseline)
- Date: 2026-07-14

## Scope

Production hardening of the single-camera calibration workflow: detailed,
traceable calibration-quality diagnostics derived entirely from the existing
reprojection report. No calibration mathematics, solver parameters, frame
selection, or numerical results change in this wave.

## What was added

### Core (`calibration/camera_intrinsics`)

New `camera_quality_diagnostics.{hpp,cpp}`:

- **Per-view diagnostics** from `reprojection_report.yaml` views: view_index,
  frame_path, timestamp_ns, pose_ok, point_count (valid target observations),
  per-view reprojection RMS, mean and max reprojection error, and a stable
  worst-first ranking (`worst_rank`, ties broken by view_index).
- **Aggregate diagnostics**: calibrated view count, total observation count,
  overall RMS, median per-view RMS, nearest-rank 95th-percentile per-view RMS
  (`p95_view_rmse_px`), and maximum per-view RMS.
- **Outlier candidates (`median_mad_z3`)** — robust rule documented in the
  artifact itself: a view is a candidate when
  `rmse_px > median + 3 * 1.4826 * MAD` of per-view RMS (MAD = median
  absolute deviation; MAD == 0 flags nothing). Candidates are informational
  only: they are never removed and never feed back into the solver or the
  existing quality gates. No new pass/fail policy was introduced.

### Artifacts (additive, backward-compatible)

`camera-calibrate` now additionally writes, when the reprojection report is
available:

- `view_quality.csv` — all views ranked worst-first
  (`worst_rank,view_index,frame_path,timestamp_ns,pose_ok,point_count,rmse_px,mean_error_px,max_error_px,robust_score,outlier_candidate`).
- `quality_summary.yaml` — schema `mscal.camera_quality_summary.v1` with
  `informational_only: true`, the aggregates, the documented outlier method
  block, and a top-5 `worst_views` list.

Both are indexed in `artifacts.yaml` as `view_quality` / `quality_summary`
(same optional-artifact pattern as `reprojection_residuals`). Existing
artifact names, schemas, exit codes, and the quality-gate semantics are
unchanged.

### Report

`calibration_report.md` gains a `## Quality Diagnostics` section (aggregates,
outlier method with threshold, informational-only label) and a
`### Worst Views by Per-View RMS` table. Without diagnostics the section
renders "Quality diagnostics unavailable."

### GUI (bounded, M6j7 visual system)

`camera_panel.cpp` gains a "Quality diagnostics" section between Reprojection
metrics and Top reprojection views, shown in the shared camera artifact panel
(Artifact Review; the Camera Calibration run flow surfaces its results through
the same panel via artifact auto-load):

- aggregates table + outlier candidate count/threshold,
- explicit note: "Outlier candidates (median_mad_z3) are informational only;
  no views were removed.",
- "Worst views by per-view RMS" table; long frame paths use the existing
  `draw_value_ellipsized` clipping/tooltip helper,
- legacy bundles without `quality_summary.yaml` show
  "Quality diagnostics unavailable (bundle has no quality_summary.yaml)."

`artifact_bundle_loader.cpp` registers `view_quality.csv` and
`quality_summary.yaml` as **optional** camera bundle files, parses
`quality_summary.yaml` when present, warns (does not fail) on malformed
content, and warns when `artifacts.yaml` indexes the new keys but the files
are missing. Old bundles keep loading unchanged.

## Numerical no-change verification

Baseline captured at `c7059e6` (before any change), re-run after
implementation, both fixtures with
`camera-calibrate --image-width 640 --image-height 480 --profile relaxed`:

- `tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml`
- `tests/fixtures/target_observations/aprilgrid_synthetic.yaml`

`result.yaml` (intrinsics + distortion + RMS), `quality.yaml`,
`reprojection_report.yaml`, and `reprojection_residuals.yaml` are
**byte-identical** before vs after for both fixtures (`diff -q`). Exit codes
unchanged (0). Solver behavior untouched.

## Xvfb visual inspection (screenshots kept outside the repository)

Host has a working Xvfb; inspection used the existing
`--open-artifacts ... --start-page artifact --smoke-render-frames 5
--screenshot <path>` tooling with output under the session scratchpad.

- **Modern bundle** (freshly generated in `/tmp` scratch): file list shows
  `view_quality.csv (optional) present` and `quality_summary.yaml (optional)
  present`; panel renders result/intrinsics/quality sections as before.
- **Quality diagnostics section**: aggregates table
  (calibrated_view_count 8, total_observation_count 560, overall/median/p95/
  max per-view RMS), outlier_candidate_count 2 with threshold, the
  informational-only note, and the worst-views table (ranks 1–5, frame paths,
  outlier_candidate true/true/false/false/false) — matching
  `quality_summary.yaml` exactly.
- **Legacy bundle** (`examples/artifacts/camera_calibrate_minimal`): loads
  cleanly; section shows "Quality diagnostics unavailable (bundle has no
  quality_summary.yaml)."; Top reprojection views and the rest of the panel
  render unchanged.

Note (pre-existing, not introduced by M7a): the Quality Gate Decisions table
uses `ImGuiTableFlags_ScrollX` and stretches to the visible child bottom, so
sections below it (including the new diagnostics) require scrolling in a
static capture; the diagnostics screenshot above was taken with a bundle
variant without `gate_results` to expose the section in a single frame.

## Tests

- `unit_camera_quality_diagnostics` (new) — aggregates, median/MAD math,
  nearest-rank p95, ranking + tie stability, MAD==0 flags nothing, empty
  report, CSV header/order/quoting/determinism, YAML keys and
  informational-only wording.
- `unit_camera_calibration_report_markdown` (extended) — new section with and
  without diagnostics, worst-view table, informational label, artifact list.
- `unit_artifact_bundle_loader` (extended) — modern bundle parses the
  diagnostics; legacy example bundle reports diagnostics unavailable;
  malformed `quality_summary.yaml` degrades to a warning, never a load error.
- `e2e_camera_calibrate` (extended) — eight-file output set, new
  `artifacts.yaml` keys, `quality_summary.yaml` / `view_quality.csv` content
  checks, report heading; dataset-error paths still write no artifacts.
- `e2e_native_gui_camera_quality_diagnostics` (new) — model/loader/panel
  symbols, legacy example bundles stay free of M7a artifacts, core module
  documents the outlier rule, docs updated.

## Validation actually performed

- `bash scripts/check_env.sh` — 14 OK / 0 WARN / 0 FAIL.
- `cmake --build build/desktop-dev` — clean.
- Focused ctest (camera calibration, residuals, quality, report, bundle
  loader, discovery, GUI, camera e2e) — pass.
- Full `ctest --test-dir build/desktop-dev` — 103/103 (was 101/101; +2 new
  tests: `unit_camera_quality_diagnostics`,
  `e2e_native_gui_camera_quality_diagnostics`).
- `bash scripts/build_and_test.sh system-deps` — 87/87 (was 85/85; the same
  two new tests also run in this preset).
- Byte-identical calibration outputs (section above).
- Xvfb screenshot inspection (section above); screenshots and generated
  calibration outputs kept outside the repository.

During the full run, the pre-existing `unit_artifact_residual_discovery`
expectation ("four required and two optional files, all existing") was
updated for the M7a optional files, which are correctly absent from the
legacy example bundle (now four required + four optional, with the two M7a
entries required to be absent and optional).

## Pending / limitations

- Outlier candidates are per-view RMS based; per-corner robust statistics
  (from `reprojection_residuals.yaml`) remain a possible future wave.
- The diagnostics section placement inherits the pre-existing gate-table
  stretch behavior described above; a scroll-layout polish wave could revisit
  how ScrollX tables size themselves inside the artifact panel.
- Example artifact bundles are intentionally left without the new files so
  they keep exercising the legacy "diagnostics unavailable" path.
