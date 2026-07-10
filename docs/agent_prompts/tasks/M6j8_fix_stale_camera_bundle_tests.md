Wave: M6j8
Title: Fix stale camera example-bundle tests
Type: Test maintenance and Phase 1 baseline repair

Base branch: wave/phase1-m6j7-global-visual-polish
Base commit: b402ea3
Create branch: wave/phase1-m6j8-fix-stale-camera-bundle-tests

Objective:
Restore the full desktop test baseline by correcting the two stale tests that
still assume the old four-file `camera_calibrate_minimal` example bundle.

Required changes:
- Reproduce `unit_artifact_residual_discovery` and
  `unit_camera_calibration_report_loader` on the verified base.
- Inspect commit `2a35a28`, the current example bundle, artifact contract,
  production loaders, and test expectations; determine intended contents and
  behavior.
- Update stale fixtures or expectations for the intended artifact set while
  preserving substantive coverage of discovery, residual/report loading,
  required/optional files, and malformed/missing-file behavior.
- Prefer test-only changes unless evidence demonstrates a scoped production
  defect; add focused regression coverage where necessary.

Non-goals:
- No calibration-math, artifact-schema, CLI, GUI visual, path-picker, or
  native-dialog changes.
- No example artifact removal, broad fixture redesign, unrelated cleanup, or
  M7 work.
- Do not push.

Acceptance criteria:
- Both target tests pass against the current intended bundle with substantive
  residual and report coverage.
- Production behavior and schemas remain unchanged unless a genuine scoped
  defect is found and documented.
- Full `desktop-dev` and `system-deps` validation passes; existing M6j7 GUI and
  M6j6 path-picker tests remain passing.
- The committed tree excludes generated output, screenshots, build files,
  `imgui.ini`, literal `./~`, and local-only settings; working tree is clean.

Special repository state:
- Verify the base branch resolves exactly to `b402ea3`, the initial tree is
  clean apart from this task contract, and commits `e1dab5c`, `712feec`, and
  `b402ea3` remain preserved without history rewriting.
- Inspect any repository-local literal `./~` before removal; never run
  `rm -rf ~`.
- Confirm both failures on the verified base before modifying tests. If either
  already passes, follow the evidence and avoid unnecessary changes.

Additional validation:
- `bash scripts/check_env.sh`
- `ctest --test-dir build/desktop-dev --output-on-failure -R "unit_artifact_residual_discovery|unit_camera_calibration_report_loader"`
- `cmake --build build/desktop-dev`
- `ctest --test-dir build/desktop-dev --output-on-failure`
- `bash scripts/build_and_test.sh system-deps`
- Use actual registered test names if they differ.

Documentation:
Update directly relevant test documentation only if existing documentation is
inaccurate.

Commit title:
test: update camera bundle expectations
