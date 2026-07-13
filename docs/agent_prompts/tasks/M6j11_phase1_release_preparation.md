Wave: M6j11
Title: Phase 1 release preparation and integration review
Type: Release documentation, validation audit, and integration preparation

Base branch: wave/phase1-m6j10-imu-raw-preview-scaling
Base commit: 239a1a5
Create branch: wave/phase1-m6j11-phase1-release-preparation

Objective:

Prepare the completed Phase 1 Camera/IMU native GUI work for integration or
pull-request review. Consolidate release documentation, validation evidence,
known limitations, and the complete change history without adding new product
features.

Required changes:

- Review the complete Phase 1 history through commit `239a1a5`.
- Create a concise Phase 1 release summary covering: Camera workflow, IMU
  workflow, Artifact Review, Reports / Export, fixed-layout GUI, native path
  picker and path safety, visual polish and responsive layout, final
  real-display validation, and per-axis accelerometer preview scaling.
- Create or update a validation matrix containing: desktop-dev 101/101,
  system-deps 85/85, real X11 GUI validation, native open/save/folder dialog
  validation, normal and narrow viewport validation, Camera EuRoC calibration
  result, IMU calibration and Allan artifact result, and unified export result.
- Record known limitations accurately.
- Verify the M6j10 Shared / Per-axis control through an actual interactive mouse
  click if a real display session is available.
- Review the complete diff from the appropriate pre-Phase-1 integration base
  through `239a1a5`.
- Identify the most appropriate integration target branch from repository
  history and current branches.
- Document the recommended merge or pull-request strategy.
- Do not perform the merge, push, rebase, squash, or history rewrite.
- Update stale documentation only where evidence shows it is inaccurate.
- Add no production feature unless required to correct a release-blocking defect
  discovered during validation.
- Create `docs/manual_validation/runs/m6j11_phase1_release_preparation.md`.
- Create or update the repository's appropriate release-notes document.

Non-goals:

- No new GUI functionality.
- No calibration-math changes.
- No CLI or schema changes.
- No native-dialog or path-semantics changes.
- No stereo, multi-camera, extrinsics, streaming, async execution, or M7 work.
- No merge, push, rebase, squash, or tag creation.
- No unrelated cleanup.

Acceptance criteria:

- Phase 1 scope and commit history are accurately summarized.
- Validation evidence is consolidated and traceable.
- Known limitations are clearly separated from completed validation.
- The full `desktop-dev` and `system-deps` baselines pass.
- The M6j10 interactive toggle result is recorded honestly.
- The recommended integration target and merge strategy are documented.
- No generated outputs, screenshots, `imgui.ini`, literal `./~`, build files, or
  local settings are committed.
- Working tree is clean after commit.
- Nothing is pushed.

Special repository state:

- Verify the clean base is `239a1a5`.
- Preserve all existing commits and branch history; do not rewrite the M6j5–M6j10
  chain.
- Inspect any repository-local `./~` before removal; never execute `rm -rf ~`.

Additional validation:

```bash
bash scripts/check_env.sh
cmake --build build/desktop-dev
ctest --test-dir build/desktop-dev --output-on-failure
bash scripts/build_and_test.sh system-deps
```

Use the existing real X11 display for the one-click Shared / Per-axis toggle
check if available. Do not claim this validation if it was not actually
performed.

Documentation:

Create `docs/manual_validation/runs/m6j11_phase1_release_preparation.md` and the
consolidated Phase 1 release note.

Commit title: docs: prepare phase1 gui release
