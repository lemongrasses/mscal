Wave: M7b
Title: Single-camera dataset preflight quality assessment
Type: Production hardening, dataset diagnostics, artifacts, and GUI integration

Base branch: wave/m7a-single-camera-quality-diagnostics
Base commit: 1ae1699
Create branch: wave/m7b-single-camera-dataset-preflight-quality

Objective:
Add a deterministic, advisory-only pre-calibration quality assessment for
single-camera datasets so operators can judge whether captured images and
target observations are sufficiently diverse and usable before running
calibration. Must not change target detection results, selected
observations, solver inputs, calibration mathematics, quality-gate
semantics, or automatically remove frames.

Required changes:
- Audit dataset inspection, target detection, coverage guidance,
  observation-selection workflow, Camera GUI status panels, artifact model,
  and reports; reuse existing detected observations and image metadata.
- Dataset-level preflight diagnostics, where data permits: total input image
  count, detected view count, detection success ratio, observation-count
  distribution, image-plane target coverage (incl. center/edge/corner),
  target-size distribution as a distance/scale proxy, target-centroid
  distribution, orientation/perspective diversity from observation geometry
  (labeled as an image-space proxy unless true geometry is computed),
  redundant/highly-similar observation candidates,
  insufficient-coverage/diversity warnings, and optional image sharpness
  diagnostics when images are available.
- All recommendations informational; never delete, reject, reorder, or
  deselect images. Document all formulas, normalization rules, thresholds,
  and fallbacks. Prefer robust, deterministic metrics.
- Artifacts: backward-compatible optional artifacts following repository
  naming conventions (e.g. `dataset_quality_summary.yaml`,
  `dataset_view_quality.csv`; final names after inspecting conventions).
  Summary includes schema id, input/detected counts, detection ratio,
  coverage metrics, scale/diversity metrics, redundancy count, advisory
  findings, and a clearly documented advisory readiness classification that
  does not replace the post-calibration quality gate. Per-view rows include
  stable identifiers (view index, image path/frame id), detection state,
  observation count, normalized centroid, normalized area/scale proxy,
  coverage cells, orientation/perspective proxy, sharpness if available,
  redundancy candidate state, and advisory notes.
- Integration: generate diagnostics after target observations are available
  and before calibration; integrate the summary into the Camera workflow;
  show readiness, key metrics, and actionable recommendations in the Camera
  GUI (M6j7 visual system; existing clipping/tooltip helpers); preserve the
  existing coverage visualization; legacy bundles/workflows show a clear
  "dataset diagnostics unavailable" state; add a concise preflight section
  to relevant reports or workflow summaries where appropriate; register
  optional artifacts without making them mandatory.
- Artifact Review: display the new diagnostics where applicable. Correct the
  documented Quality Gate Decisions table stretching/scrolling issue only via
  a small bounded layout fix if it blocks access to sections below it. No
  redesign.
- Tests: focused deterministic coverage for aggregate metrics, coverage and
  scale calculations, orientation/diversity proxies, redundancy detection,
  threshold boundaries, missing-image fallback, observations-only operation,
  legacy bundles, artifact serialization/loading, GUI availability and
  unavailable states, no automatic frame rejection, and no solver-input
  changes. Small synthetic fixtures only.

Non-goals:
- No stereo/multi-camera support, rig/pair abstractions, or camera-IMU work.
- No calibration solver or target-detector algorithm changes.
- No automatic image rejection or observation selection; no recalibration
  loop.
- No modification of post-calibration M7a diagnostics.
- No breaking artifact-schema changes; no CLI incompatibility.
- No broad GUI redesign; no packaging or installer changes.
- No unrelated cleanup. Do not push.

Acceptance criteria:
- Preflight diagnostics are deterministic and derived from existing images or
  target observations; operators can identify weak coverage, poor diversity,
  excessive redundancy, and low detection ratio before calibration.
- Recommendations are clearly advisory and never alter dataset or solver
  inputs; existing target observations and deterministic calibration outputs
  remain unchanged; quality-gate behavior and M7a diagnostics unchanged.
- New artifacts optional and backward-compatible; legacy bundles load.
- Camera GUI and Artifact Review expose the diagnostics clearly.
- Full desktop-dev and system-deps suites pass; all existing Phase 1, M7a,
  Camera, report, artifact, GUI, and path-picker tests remain passing.
- No generated outputs, screenshots, build files, `imgui.ini`, literal
  `./~`, or local settings committed; clean tree after commit; nothing
  pushed.

Special repository state:
- Clean base is `wave/m7a-single-camera-quality-diagnostics` @ `1ae1699`;
  M7a is not merged to main and must not be rebased, squashed, or rewritten.
- Single-camera operation is the only supported camera topology.
- Inspect any repository-local literal `./~` before removal; never run
  `rm -rf ~`.

Additional validation:
- `bash scripts/check_env.sh`
- `cmake --build build/desktop-dev`
- Focused tests: dataset inspection, target observations, coverage guidance,
  dataset preflight diagnostics, camera artifact serialization/loading,
  Camera GUI, Artifact Review, legacy bundles, M7a quality diagnostics,
  calibration output stability.
- `ctest --test-dir build/desktop-dev --output-on-failure`
- `bash scripts/build_and_test.sh system-deps`
- Compare deterministic target-observation and calibration outputs before and
  after; confirm frame selection, intrinsics, distortion, reprojection
  outputs, and quality-gate results unchanged.
- Xvfb inspection: Camera dataset status with strong and with weak/incomplete
  diagnostics; Artifact Review with the new artifacts; legacy unavailable
  state; narrow viewport. Screenshots and generated artifacts stay outside
  the repository.

Documentation:
Create `docs/manual_validation/runs/m7b_single_camera_dataset_preflight_quality.md`
covering metrics and formulas, advisory thresholds, interpretation
limitations, GUI workflow, artifact contents, automated validation, Xvfb
inspection, and known limitations.

Commit title:
feat: add camera dataset preflight diagnostics
