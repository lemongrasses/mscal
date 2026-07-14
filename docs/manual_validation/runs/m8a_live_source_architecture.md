# M8a live camera and IMU source architecture

Design-only wave. No production code, tests, schemas, or GUI behavior were
changed; the deliverable is the live-source architecture and its integration
plan.

## What was produced

- [`docs/architecture/live_source_architecture.md`](../../architecture/live_source_architecture.md)
  — audit of the existing file-based source paths, live Camera/IMU source
  contracts and responsibility boundaries, deterministic lifecycle state
  machine, conceptual data envelopes, timestamp precedence and clock-domain
  policy, bounded no-silent-loss buffering rules with a separated preview
  path, managed-workspace recording layout, guided GUI capture flow, backend
  capability model, threading/shutdown rules, fake-backend testing matrix,
  M8b–M8h implementation roadmap, risk register, and explicit non-goals.
- [`docs/agent_prompts/tasks/M8a_live_source_architecture.md`](../../agent_prompts/tasks/M8a_live_source_architecture.md)
  — the wave task contract.
- [`docs/native_gui_calibration_workflow_design.md`](../../native_gui_calibration_workflow_design.md)
  and [`docs/native_gui_workbench.md`](../../native_gui_workbench.md) now list
  Live camera / Live IMU capture as **planned, not implemented**, linking to
  the architecture document.

## Design review against repository code

Every integration point in the architecture was checked against real code at
base commit `c3ca4021885622c465ff5a2579d50460381b684d`:

- Adapter contracts and finite-dataset assumption:
  `adapters/common/camera_dataset_reader.hpp`, `imu_dataset_reader.hpp`,
  registries, `camera_image_folder`, `euroc_camera`, `imu_csv`.
- Recorded-camera sidecar compatibility was verified against the actual
  parser (`camera_timestamp_sidecar.cpp`): `filename` + `timestamp_ns` header
  columns with header-driven nanosecond inference.
- Recorded-IMU CSV compatibility was verified against the imu_csv header
  aliases (`timestamp_ns`, `wx..wz`, `ax..az`; extra columns tolerated).
- Managed workspace and sanitizer: `managed_session_root()` /
  `sanitize_session_component()`; the proposed `camera/recording/` and
  `imu/recording/` leaves are additive.
- Session persistence: optional additive blocks in `mscal.gui_session.v1`
  follow the M7c/M7d `camera.guided` / `imu.guided` precedent.
- Capability and optional-dependency pattern: `CapabilityRegistry`,
  `MSCAL_WITH_*` options, vcpkg manifest features, and the
  `MSCAL_WITH_NATIVE_FILE_DIALOGS` disabled-control-with-tooltip precedent.
- Headless smoke precedent: `--smoke-exit-*` flags in
  `apps/mscal_gui/main.cpp` exit before the render loop.
- The doc-presence test `e2e_native_gui_calibration_workflow_design.py` was
  inspected before editing the workflow design doc; all required needles
  (including `live camera`) are preserved.

Everything the architecture references that does not yet exist (live source
interfaces, recorder, fakes, backends, GUI capture controls, smoke flags,
manifest schema) is explicitly marked as future work in a named wave.

## Validation record

Observed on 2026-07-14 (documentation-only diff; suites run to confirm no
regression):

- `bash scripts/check_env.sh`: 14 OK, 0 WARN, 0 FAIL.
- `cmake --build build/desktop-dev`: passed (no work to do — no source
  changes).
- `ctest --test-dir build/desktop-dev --output-on-failure`: 108/108 passed.
- `bash scripts/build_and_test.sh system-deps`: 90/90 passed.

No production tests were added; this is an architecture wave.

## Limitations

- Nothing is implemented: no live backend, no acquisition threads, no
  recording, no device discovery, and no live GUI controls exist.
- Proposed numeric defaults (queue capacities, drop thresholds, stop
  timeout) are design proposals to be fixed in M8b–M8e, not validated
  values.
- Single-camera-only scope; no stereo, rig, pair, or multi-camera concepts.
- No PTP, no Camera–IMU synchronization, and no Camera–IMU temporal or
  extrinsic calibration are designed or planned within M8a–M8h.
