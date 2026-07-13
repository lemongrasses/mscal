Wave: M7a
Title: Single-camera calibration quality diagnostics
Type: Production hardening, diagnostics, artifacts, and GUI review

Base branch: main
Base commit: c7059e6
Create branch: wave/m7a-single-camera-quality-diagnostics

Objective:
Strengthen production readiness of the existing single-camera calibration
workflow by adding detailed, traceable calibration-quality diagnostics derived
from existing calibration observations, residuals, and solver outputs. Do not
alter camera calibration mathematics, optimize parameters differently,
automatically remove frames, or change the numerical calibration result.

Required changes:
- Audit the current camera quality gate, residual artifacts, calibration
  summary, report generation, artifact loading, GUI result panels, and tests.
- Add per-view diagnostics derived from existing calibration results, where
  data permits: image/frame identifier, valid target observation count,
  per-view reprojection RMS, mean and maximum reprojection error, and a
  ranking of worst-performing views.
- Add aggregate diagnostics: calibrated view count, total observation count,
  overall RMS, median per-view RMS, a percentile (or equivalent) high-error
  summary, and maximum per-view RMS.
- Add diagnostic-only outlier-candidate identification using a documented
  robust statistical method; candidates are never removed automatically and
  never change solver output.
- Reuse existing quality-gate semantics; keep new metrics informational unless
  an existing threshold clearly applies. Do not invent a new pass/fail policy.
- Produce additive, backward-compatible quality artifacts (e.g.
  `camera_view_quality.csv`, `camera_quality_summary.yaml`), following
  repository naming conventions after inspecting existing artifacts.
- Register new artifacts in artifact discovery/indexing without breaking older
  bundles that do not contain them; older bundles must continue loading with a
  clear "diagnostics unavailable" state.
- Extend the Markdown calibration report with a concise quality-diagnostics
  section and a worst-view table.
- Display the new summary and worst-view diagnostics in the existing Camera
  results and Artifact Review GUI where appropriate; keep GUI changes bounded
  and consistent with the M6j7 visual system; long image names and paths use
  existing wrapping/clipping/tooltip helpers.
- Add focused unit, artifact-loader, report, CLI/E2E, and GUI regression
  coverage; add deterministic fixtures only where required.

Non-goals:
- No stereo or multi-camera functionality; no camera-pair, rig, or
  multi-camera abstractions.
- No Camera–IMU extrinsic calibration.
- No calibration solver or camera-model changes.
- No automatic frame rejection, iterative recalibration, or modification of
  raw observations.
- No breaking artifact-schema change.
- No CLI command removal or incompatible argument change.
- No GUI redesign, packaging, or installer work.
- No unrelated cleanup.
- Do not push.

Acceptance criteria:
- Existing calibration numerical outputs (intrinsics, distortion, overall RMS,
  solver behavior) remain unchanged for existing deterministic fixtures.
- Per-view and aggregate quality diagnostics are generated from existing
  solver results; worst views are identifiable by stable frame or image
  identifiers.
- Diagnostic outlier candidates are clearly labeled informational and never
  removed automatically; existing quality-gate semantics remain intact.
- New artifact additions are backward-compatible; old bundles without the new
  files still load successfully.
- Camera GUI and Artifact Review expose the diagnostics without disrupting
  existing workflows.
- All Phase 1 Camera, GUI, artifact, path-picker, and report tests remain
  passing; full desktop-dev and system-deps suites pass.
- No generated runtime outputs, screenshots, build files, `imgui.ini`, literal
  `./~`, or local settings are committed; working tree is clean after commit.
- Nothing is pushed.

Special repository state:
- Phase 1 release baseline is `c7059e6`; previous validated baseline is
  desktop-dev 101/101 and system-deps 85/85.
- Single-camera operation is the only supported camera topology.
- Do not rewrite, squash, or reorder Phase 1 history.
- Inspect any repository-local literal `./~` before removal; never run
  `rm -rf ~`.

Additional validation:
- `bash scripts/check_env.sh`
- `cmake --build build/desktop-dev`
- Focused tests for camera calibration, calibration residuals, quality gates,
  artifact discovery/loading, calibration report generation, Camera GUI result
  display, Artifact Review, and legacy bundles without the new diagnostic
  artifacts.
- `ctest --test-dir build/desktop-dev --output-on-failure`
- `bash scripts/build_and_test.sh system-deps`
- Compare deterministic calibration outputs before and after implementation to
  confirm intrinsics, distortion coefficients, overall RMS, and solver
  behavior did not change.
- Use existing Xvfb/frame-capture tooling to inspect the Camera result and
  Artifact Review diagnostic presentation; keep screenshots and generated
  calibration outputs outside the repository.

Documentation:
Create `docs/manual_validation/runs/m7a_single_camera_quality_diagnostics.md`.

Commit title:
feat: add camera calibration quality diagnostics
