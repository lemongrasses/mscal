# M7d GUI-native guided IMU calibration workflow

Wave: M7d

Title: GUI-native guided IMU calibration workflow

Type: IMU GUI workflow and session workspace refinement

Base branch: wave/m7c-gui-native-guided-camera-workflow

Base commit: f56e4f0438e1d2b9cec4d9e91a8f46dade79e406

Create branch: wave/m7d-gui-native-guided-imu-workflow

Objective:

Replace the normal path-driven IMU workflow with a guided CSV workflow
consistent with M7c. An operator selects raw IMU data, confirms sensor and CSV
interpretation, previews it, runs Allan calibration, reviews results, and
exports without selecting intermediate output or artifact directories.

Required changes:

- Make Guided mode the default IMU workflow with Source, Data Mapping,
  Units / Sample Rate, Preview, Calibrate, and Results / Export steps.
- Expose session name, CSV path, sensor identifier, timestamp/gyro/accel column
  mappings, supported units, inferred or manually overridden sample rate, and
  the normal workflow actions.
- Add structured CSV interpretation state and validate required/distinct
  columns, finite monotonic timestamps, sufficient samples, units, plausible
  inferred rate, and a positive manual override.
- Inspect CSV headers and safely suggest common timestamp, gyro, and accel
  columns. Infer delimiter, timestamp scale, and sample rate only where
  deterministic and display all suggestions for operator confirmation.
- Reuse the M7c managed workspace and sanitizer, adding
  `/tmp/mscal/<session>/imu/calibration` and using the existing `reports`
  directory. Never delete an old workspace when the session name changes.
- Preserve the file-driven Allan artifact, calibration output, artifact bundle,
  parsing override, and command/config inspection controls in collapsed
  Advanced sections with existing M6j6 pickers.
- Define explicit precedence between guided values and advanced overrides; do
  not silently mix them.
- Validate and materialize existing CLI inputs before invoking the unchanged
  `imu-calibrate` path. Automatically load raw preview, Allan curves, noise
  summary, report, and artifacts.
- Preserve M6j7 styling, narrow layouts, and M6j10 Shared/Per-axis
  accelerometer scaling.
- Persist guided IMU settings as optional backward-compatible session fields;
  legacy sessions and artifact bundles must remain safe.
- Add focused deterministic coverage for parsing/suggestions, mappings, units,
  timestamp/rate validation and override, managed paths, guided defaults,
  advanced availability and precedence, result loading, legacy sessions,
  M6j10 scaling, path safety, and noninteractive headless smoke.

Non-goals:

- No live IMU streams, Camera workflow redesign, stereo or multi-camera work,
  Camera-IMU extrinsics, Allan/noise/calibration math changes, artifact or CLI
  incompatibility, native-dialog changes, broad CSV import framework,
  packaging work, or unrelated cleanup.
- Do not push.

Acceptance criteria:

- A CSV IMU calibration needs only raw source selection and confirmation of GUI
  mappings, units, and sample rate.
- Intermediate output and artifact paths are managed automatically.
- Existing CLI behavior, deterministic outputs, artifact formats, raw preview,
  Allan curves, noise summary, report, and auto-loading remain valid.
- M6j10 scaling and the legacy advanced workflow remain available.
- Configuration precedence and backward-compatible sessions are tested.
- Full desktop-dev and system-deps suites pass.
- No generated output, screenshots, build files, `imgui.ini`, literal `./~`,
  datasets, or local settings are committed.
- The working tree is clean after commit.

Special repository state:

- Verify the clean base is
  `f56e4f0438e1d2b9cec4d9e91a8f46dade79e406`.
- Preserve M7a-M7c history without rebase or squash.
- Reuse the M7c workspace and session architecture.
- Inspect any repository-local `./~` before removal; never execute
  `rm -rf ~`.

Additional validation:

- Run `bash scripts/check_env.sh`.
- Run `cmake --build build/desktop-dev`.
- Run focused tests for IMU CSV loading, raw preview, Allan calibration,
  sample-rate handling, session persistence, managed workspaces, M6j10
  scaling, path safety, legacy advanced behavior, and Camera guided
  regression.
- Run `ctest --test-dir build/desktop-dev --output-on-failure`.
- Run `bash scripts/build_and_test.sh system-deps`.
- Use Xvfb and frame capture outside the repository for fresh Guided IMU,
  column suggestions and manual mappings, validation failures, raw preview,
  Shared/Per-axis views, completed results, Advanced, and 640 px layout.
- Compare deterministic IMU artifacts before and after implementation,
  including Allan curves, noise parameters, reports, quality, and artifact
  contents.

Documentation:

- Create `docs/manual_validation/runs/m7d_gui_native_guided_imu_workflow.md`
  covering guided flow, mappings, units, inference, workspace, advanced
  precedence, sessions, validation, and limitations.
- Update the operator guide so the normal IMU demonstration does not require
  output or artifact directory selection.

Commit title:

gui: add guided imu calibration workflow
