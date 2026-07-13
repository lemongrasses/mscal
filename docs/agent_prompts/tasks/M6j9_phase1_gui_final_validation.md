Wave: M6j9
Title: Phase 1 GUI final validation and demo sign-off
Type: Validation, documentation, and release-readiness review

Base branch: wave/phase1-m6j8-fix-stale-camera-bundle-tests
Base commit: 3aace32
Create branch: wave/phase1-m6j9-phase1-gui-final-validation

Objective:

Perform the final Phase 1 validation of the polished Camera/IMU native GUI,
including the documented demo workflow, automated regression baseline, page
rendering, output-package verification, and native path-picker validation
where the environment permits.

Required changes:

- Review the Phase 1 operator guide, demo checklist, M6j6 path-picker
  documentation, and M6j7 visual-validation documentation.
- Execute the complete available Camera workflow: dataset inspection, target
  detection, observation selection, camera calibration, artifact review.
- Execute the complete available IMU workflow: CSV load, raw preview, Allan
  calibration, Allan/noise artifact review.
- Verify unified Camera + IMU Reports / Export outputs, including manifest and
  summary files.
- Validate Home, Camera, IMU, Artifact Review, and Reports / Export at normal
  and narrow viewport sizes.
- Re-run all supported GUI smoke modes and confirm they cannot open native
  dialogs.
- On a real display-enabled session, test native open-file, save-file, and
  folder dialogs: successful selection, cancel preserving the previous value,
  Use Default, invalid-path feedback, native-dialog-unavailable fallback.
- If no real display or portal session is available, complete all automated
  and Xvfb validation and record native-dialog interaction as pending; do not
  claim it passed.
- Verify generated output paths are outside the repository and no literal
  repo-local `./~` is created.
- Update outdated test counts, commands, screenshot descriptions, or workflow
  instructions in directly relevant documentation.
- Add or update focused automated validation only where an actual coverage
  gap is found; correct small documentation or validation-harness defects
  within scope.
- Do not make product-feature changes merely to improve the sign-off result.

Non-goals:

- No calibration-math changes.
- No CLI, artifact-schema, manifest-schema, or session-schema changes.
- No path-normalization or native-dialog backend changes.
- No new GUI features or broad visual redesign.
- No async execution, streaming, stereo, multi-camera, extrinsics, or M7 work.
- No unrelated cleanup.
- Do not push.

Acceptance criteria:

- `desktop-dev` full suite passes from the current 100/100 baseline or a
  documented higher count.
- `system-deps` full suite passes from the current 84/84 baseline or a
  documented higher count.
- All five GUI pages render successfully at normal desktop size; narrow
  rendering is checked for at least Home, Camera, IMU, Artifact Review, and
  Reports.
- Camera, IMU, Artifact Review, and unified export workflows are validated
  using repository-supported fixtures or demo data.
- Generated Camera, IMU, manifest, and summary artifacts are inspected for
  expected presence and consistency.
- M6j4 navigation, M6j6 path-picker behavior, and M6j7 visual regression
  tests remain passing.
- Native-dialog interaction results are reported accurately as passed,
  failed, or unavailable.
- No generated artifacts, screenshots, build outputs, `imgui.ini`, literal
  `./~`, or local configuration are committed; working tree is clean after
  commit.

Special repository state:

- Verify the exact clean base `3aace32`; preserve existing history.
- Inspect a repository-local `./~` before removal and never execute
  `rm -rf ~`.
- Use temporary directories outside the repository for demo outputs and
  screenshots.
- Existing M6j8 baseline: `desktop-dev` 100/100, `system-deps` 84/84.

Additional validation:

```bash
bash scripts/check_env.sh
cmake --build build/desktop-dev
ctest --test-dir build/desktop-dev --output-on-failure
bash scripts/build_and_test.sh system-deps
```

Run all registered GUI, demo-guide, path-picker, visual-polish,
artifact-review, Camera, IMU, and unified-export focused tests using their
actual CTest names. Use the existing Xvfb/frame-capture tooling to inspect
all five pages at normal and narrow sizes; keep captures untracked. Follow
the operator guide and demo checklist as closely as fixtures and environment
permit, recording exact commands, inputs, outputs, viewport sizes, and
limitations.

Documentation:

Create `docs/manual_validation/runs/m6j9_phase1_gui_final_validation.md`.

Commit title: test: validate phase1 gui release
