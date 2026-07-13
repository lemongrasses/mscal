# M7c GUI-native guided camera calibration workflow

Wave: M7c

Title: GUI-native guided camera calibration workflow

Type: Camera GUI workflow and session workspace refinement

Base branch: wave/m7b-single-camera-dataset-preflight-quality

Base commit: 900cb3c

Create branch: wave/m7c-gui-native-guided-camera-workflow

Objective:

Replace the path-driven Camera GUI with a default guided workflow in which an
operator selects raw camera data, configures the target and camera in the GUI,
and runs detection, dataset review, calibration, result review, and export
without selecting intermediate YAML files or output directories. Preserve the
existing CLI, calibration implementation and artifacts, M7a and M7b
diagnostics, and M6j6 path-safety behavior.

Required changes:

- Make Guided mode the default Camera workflow with the sequence Source,
  Target, Camera, Detect, Dataset Quality, Calibrate, and Results / Export.
- Expose session name, image-folder or EuRoC source, raw dataset path,
  checkerboard or AprilGrid settings, camera and distortion models, sensor
  identifier, automatically discovered image dimensions when possible, and
  workflow actions. Explain blocked prerequisites and keep long paths
  subordinate.
- Add validated structured checkerboard and AprilGrid GUI state and serialize
  it using the existing target-configuration YAML schema.
- Add validated sensor identifier, camera model, distortion model, width, and
  height GUI state and serialize it using the existing camera/sensor schema.
- Manage normalized paths under
  `/tmp/mscal/<sanitized-session-name>/generated`, `camera/detect`,
  `camera/selected`, `camera/calibration`, and `reports`. Changing the session
  name updates future defaults without deleting data.
- Preserve the current file-driven controls, including M6j6 Browse controls,
  under a collapsed Advanced / Import Existing section. Make generated versus
  imported configuration precedence explicit and never silently mix them.
- Before Detect or Calibrate, validate guided state, create workspace
  directories, write generated configuration files, invoke existing validated
  execution hooks, and automatically load observations, M7b preflight data,
  calibration artifacts, and M7a diagnostics.
- Persist guided Camera state through the existing session mechanism with
  optional backward-compatible additions; older sessions must load safely.
- Preserve narrow-viewport behavior and the M6j7 visual system.
- Add focused deterministic coverage for target and camera validation and
  serialization, dimension discovery, managed paths, guided defaults,
  advanced availability, precedence, existing schemas, generated execution
  settings, legacy sessions, M7a/M7b auto-loading, path safety, and
  noninteractive headless smoke.
- Update only GUI tests whose old path-driven expectations are intentionally
  replaced.

Non-goals:

- No IMU workflow redesign, live camera streams, stereo or multi-camera
  support, Camera-IMU extrinsics, calibration-math or detector changes,
  automatic image removal, artifact-schema or CLI incompatibility,
  native-dialog backend change, broad application redesign, or unrelated
  cleanup.
- Do not push.

Acceptance criteria:

- A normal file-based single-camera calibration needs only raw dataset
  selection and GUI Target and Camera fields.
- Intermediate YAML and output directories are generated and managed
  automatically using existing schemas and path rules.
- Existing CLI commands, artifacts, deterministic solver outputs, M7a
  diagnostics, and M7b preflight diagnostics remain valid and load
  automatically.
- Advanced users retain the existing imports and path overrides with explicit,
  tested precedence.
- Legacy bundles and sessions remain usable.
- Full desktop-dev and system-deps suites pass.
- No generated outputs, screenshots, build files, `imgui.ini`, literal `./~`,
  local settings, or datasets are committed.
- The working tree is clean after commit.

Special repository state:

- Verify the clean base is `900cb3c`.
- Preserve M7a and M7b history without rebase or squash.
- Single-camera operation is the only supported camera topology.
- Inspect any repository-local `./~` before removal; never execute
  `rm -rf ~`.

Additional validation:

- Run `bash scripts/check_env.sh`.
- Run `cmake --build build/desktop-dev`.
- Run focused tests for the Camera GUI, target and camera serialization,
  image-folder and EuRoC input, detector execution, camera calibration,
  session loading, M7a and M7b diagnostics, path safety, and the legacy
  advanced workflow.
- Run `ctest --test-dir build/desktop-dev --output-on-failure`.
- Run `bash scripts/build_and_test.sh system-deps`.
- Use Xvfb/frame capture outside the repository to inspect a fresh Guided
  workflow, checkerboard and AprilGrid settings, successful detection and
  preflight, completed calibration and diagnostics, Advanced / Import
  Existing, validation errors, and a 640 px layout.
- Compare deterministic observations and calibration outputs to the M7b base,
  including solver inputs, intrinsics, distortion coefficients, residuals,
  quality gates, and M7a/M7b diagnostics.

Documentation:

- Create
  `docs/manual_validation/runs/m7c_gui_native_guided_camera_workflow.md`
  covering the guided workflow, workspace, target and camera settings,
  advanced imports and precedence, legacy sessions, automated and Xvfb
  validation, and limitations.
- Update the operator guide so the normal Camera demonstration no longer
  requires manually selecting intermediate YAML or output paths.

Commit title:

gui: add guided camera calibration workflow
