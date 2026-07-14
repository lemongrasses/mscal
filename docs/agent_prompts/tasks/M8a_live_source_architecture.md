# M8a live camera and IMU source architecture

Wave: M8a

Title: Live camera and IMU source architecture

Type: Architecture, requirements, contracts, and implementation roadmap
(design-only wave; no production code changes)

Base branch: wave/m7d-gui-native-guided-imu-workflow

Base commit: c3ca4021885622c465ff5a2579d50460381b684d

Create branch: wave/m8a-live-source-architecture

Objective:

Define a production-ready architecture for adding live single-camera and live
IMU sources to the existing guided Camera and IMU calibration workflows. This
wave is design-only: it establishes source contracts, lifecycle rules, timing
semantics, buffering behavior, session recording behavior, GUI state
transitions, failure handling, and a bounded implementation roadmap before any
hardware backend is written.

Required changes:

1. Audit the existing source paths: image-folder Camera source, EuRoC Camera
   source, IMU CSV source, guided Camera workflow, guided IMU workflow,
   managed session workspace, session persistence, detector and calibration
   execution hooks, headless smoke behavior, timestamp handling, and build
   profiles / optional dependency patterns. Document which parts can be reused
   and which currently assume finite file-based datasets.
2. Define source architecture: contracts for a single live camera, a live
   six-axis IMU, and the existing file-based Camera and IMU sources, so file
   and live sources feed the same downstream calibration workflow without
   rewriting detector or calibration logic. Define responsibility boundaries
   for configuration, discovery, open/close, start/stop, acquisition,
   timestamp assignment, metadata, bounded buffering, dropped-data accounting,
   error propagation, recording, conversion into a finite calibration dataset,
   and replay. No stereo, camera-pair, rig, or multi-camera abstractions.
3. Lifecycle and state machine: deterministic states (Unconfigured,
   Configured, Opening, Ready, Capturing, Stopping, Stopped, Error), legal
   transitions, user actions and backend events causing each transition,
   cancellation and shutdown behavior, disconnect recovery, application-exit
   behavior, partial-recording usability, and idempotent stop/cleanup. Scope
   stays suitable for one local Camera source and one local IMU source.
4. Data contracts: conceptual Camera frame and IMU sample envelopes covering
   payload ownership, dimensions/pixel format, sequence numbers, device /
   host-receive / synchronized timestamps, exposure and gain metadata, units,
   sample-rate metadata, dropped-data counters, and source identifiers, plus
   ownership, copying, lifetime, and thread-boundary expectations. At most a
   very small documentation-only pseudocode example.
5. Timestamp and synchronization policy: timestamp precedence and terminology
   (device time, host monotonic receive time, synchronized/reference time,
   recorded session time), which timestamp downstream calibration consumes,
   behavior for missing/regressing/repeating device timestamps, clock-domain
   metadata, monotonicity validation, units and precision, recording of
   original and normalized timestamps, and how PTP or externally synchronized
   sources can be represented later. No PTP or clock-sync implementation.
6. Buffering and backpressure: bounded queue policies for Camera and IMU
   (capacity, producer/consumer ownership, blocking vs drop, oldest-drop vs
   newest-drop, visible dropped-data counters, overload warnings, memory
   limits, recording writer lag, GUI preview decimation, calibration-data
   preservation). No silent data loss; preview is separated from
   loss-sensitive session recording.
7. Session recording: how live capture becomes a finite dataset under the
   existing managed workspace `/tmp/mscal/<sanitized-session-name>/`,
   including a proposed `camera/recording/` and `imu/recording/` layout,
   start/stop, atomic or recoverable manifest writing, partial-session
   handling, file naming, sequence continuity, timestamp preservation, source
   metadata, dropped-data summary, replay, and Detect/Calibrate eligibility.
   Prefer compatibility with existing image-folder and CSV adapters; no
   breaking artifact or session schema.
8. Guided GUI integration: future Camera source choices (Image folder, EuRoC
   dataset, Live camera) and IMU source choices (CSV file, Live IMU), the
   normal operator flow (select source type, discover/select device,
   configure, preview, start recording, monitor duration / counts / drops,
   stop, inspect readiness, continue through existing guided calibration),
   disabled-state explanations, error states, reconnect behavior, and
   Advanced controls. Live-source controls must not appear functional until a
   backend exists.
9. Backend boundary and capability model: a small backend capability set
   (device timestamps, synchronized timestamps, exposure control, sample-rate
   configuration, device discovery, recording metadata, reconnect) and likely
   future backend categories (Camera SDK/backend, generic video backend,
   serial IMU, UDP IMU, vendor SDK IMU) without committing to a vendor SDK.
10. Threading and shutdown: acquisition thread ownership, recording writer
    ownership, GUI-thread restrictions, message passing, error reporting,
    stop timeout, backend cleanup, application shutdown, prevention of
    use-after-free and GUI blocking. No blocking device reads on the ImGui
    render thread.
11. Testing strategy: deterministic test seams (fake Camera source, fake IMU
    source, timestamp regression, device disconnect, queue overflow,
    recording writer slowdown, dropped-data accounting, partial recording,
    replay compatibility, headless smoke, shutdown while capturing) and
    which tests are unit, integration, E2E, or manual hardware validation.
12. Implementation roadmap: bounded follow-up waves (preferably M8b shared
    contracts + fake backends, M8c live Camera recording pipeline, M8d live
    IMU recording pipeline, M8e guided GUI capture integration, M8f real
    Camera backend, M8g real IMU backend, M8h validation and release
    preparation), each with prerequisites, expected production files,
    validation expectations, and stop conditions. Adjust the split only if
    repository evidence supports a safer sequence.

Non-goals:

- No production live Camera backend, live IMU backend, hardware SDK
  dependency, device discovery implementation, acquisition threads in
  production code, or recording implementation.
- No GUI controls pretending to operate live hardware.
- No PTP, Camera–IMU synchronization, or Camera–IMU extrinsic/temporal
  calibration.
- No stereo or multi-camera support.
- No calibration-math changes, detector changes, CLI incompatibility,
  artifact-schema migration, or broad refactor.
- No push.

Acceptance criteria:

- The architecture clearly explains how file and live sources feed the same
  guided calibration workflows.
- Camera and IMU source responsibilities are defined without
  over-generalizing; lifecycle transitions and failure handling are explicit.
- Timestamp semantics and clock domains are unambiguous.
- Buffering policies prohibit silent data loss; preview and loss-sensitive
  recording paths are separated.
- Live recordings convert into formats compatible with current image-folder
  and IMU CSV workflows.
- GUI behavior is specified without presenting unimplemented controls as
  functional.
- Threading and shutdown requirements are explicit; fake-backend test seams
  are defined.
- A bounded multi-wave implementation plan is provided; single-camera-only
  scope is preserved.
- No production behavior or schema changes; existing desktop-dev and
  system-deps suites remain passing; working tree is clean after commit.

Special repository state:

- Verify the clean base is `c3ca4021885622c465ff5a2579d50460381b684d`.
- Preserve M7a–M7d history without rebase, squash, or rewrite; M7a–M7d may
  remain unmerged while this architecture wave proceeds.
- Single-camera operation is the only supported camera topology; do not
  introduce stereo, rig, pair, or multi-camera concepts.
- Inspect any repository-local `./~` before removal; never execute
  `rm -rf ~`.

Additional validation:

- Run `bash scripts/check_env.sh`.
- Run `cmake --build build/desktop-dev`.
- Run `ctest --test-dir build/desktop-dev --output-on-failure`.
- Run `bash scripts/build_and_test.sh system-deps`.
- Because this is an architecture wave, do not add production tests solely to
  increase the test count.
- Review all referenced existing interfaces and workflows before finalizing
  the design; every proposed integration point must correspond to real
  repository code or be explicitly marked as future work.

Documentation:

- Create `docs/architecture/live_source_architecture.md` with architecture
  diagrams (Mermaid or text), lifecycle state diagram, Camera and IMU
  data-flow diagrams, recording workspace proposal, timestamp terminology,
  buffering policy, GUI flow, testing matrix, risk register, implementation
  roadmap, and explicit non-goals.
- Create `docs/manual_validation/runs/m8a_live_source_architecture.md`.
- Update the appropriate roadmap or GUI workflow documentation to show Live
  Camera and Live IMU as planned, not implemented.

Commit title:

docs: design live source architecture
