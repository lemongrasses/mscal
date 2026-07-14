# M8b live-source contracts and deterministic fake backends

Wave: M8b

Title: Live-source contracts and deterministic fake backends

Type: Core contracts, lifecycle, buffering, timestamps, manifests, and test
infrastructure

Base branch: wave/m8a-live-source-architecture

Base commit: 38c5e006088d1f6ac537a0a8a2ad70f5102aebcc

Create branch: wave/m8b-live-source-contracts-and-fake-backends

Objective:

Implement the bounded foundational contracts defined by M8a for one live
Camera source and one live six-axis IMU source: deterministic, thoroughly
tested source lifecycles, data envelopes, timestamp handling, bounded
delivery, drop accounting, source manifests, and fake backends. Preserve
record-then-calibrate as the formal output model. No real hardware access,
recording writers, GUI capture controls, target detection, online
calibration, or Allan processing.

Required changes:

1. Sensor-specific live Camera and live IMU source contracts (configuration,
   capabilities, open/close/start/stop/reset, lifecycle state query, bounded
   delivery, error reporting, source metadata, statistics, deterministic
   cleanup). No generic multi-sensor streaming framework; public API
   additions confined to the new live-source layer.
2. The M8a lifecycle state machine (Unconfigured, Configured, Opening, Ready,
   Capturing, Stopping, Stopped, Error) with explicit legal/illegal
   transitions, deterministic results, idempotent stop and close, safe stop
   from Error, no delivery after final shutdown, leak-free destruction,
   thread-safe state queries, and structured errors for illegal transitions.
   Timeout and capacity values remain provisional policy defaults.
3. Camera frame and IMU sample envelopes per M8a: source identifier,
   sequence number, payload ownership / immutable shared storage (camera) or
   canonical-unit gyro/accel values (IMU), optional device timestamp, host
   monotonic receive timestamp, optional synchronized timestamp, separate
   normalized selected timestamp, clock-domain metadata, timestamp status
   flags, optional exposure/gain (camera) or sample-rate (IMU) metadata, and
   backend-reported loss information. No stereo/rig/pair/multi-camera
   fields.
4. Deterministic timestamp-selection utility with sync > device > host
   precedence, preservation of every original timestamp, separate
   selected/normalized value, repeated/regressing detection, monotonic
   repair retaining original value + repaired flag + reason, unit/overflow
   validation, and no wall-clock dependence. No PTP or clock sync.
5. Bounded delivery queue (fixed capacity, reject newest when full,
   non-blocking producer, deterministic FIFO consumption) and detailed drop
   accounting separating queue overflow, backend-reported loss, sequence
   gaps, invalid payload rejection, timestamp anomalies/repairs, and
   consumer/closed rejection. Separate statistics for received, accepted,
   rejected, preview/advisory replacements, sequence gaps, timestamp
   anomalies, and backend losses.
6. Latest-value preview/advisory delivery seam that never backpressures the
   recording path, may replace pending values, and exposes replacement
   counts. No GUI, detector, preflight, provisional-calibration, or Allan
   code.
7. Camera and IMU backend capability structures (device timestamps,
   synchronized timestamps, discovery, exposure/gain or sample-rate control,
   frame-rate configuration, reconnect, recording metadata). Capabilities
   describe support only.
8. Deterministic fake Camera and fake IMU sources supporting scripted frame/
   sample counts, dimensions/pixel format or signal values, timestamps and
   intervals, sequence gaps, timestamp regressions/repeats, backend-reported
   drops, delayed (stepped) production, disconnect/error injection, stop
   while capturing, and queue-overflow scenarios. Small synthetic payloads
   only; no large fixtures; no hardware dependency.
9. Additive `source_manifest.yaml` model (`mscal.live_source_manifest.v1`)
   with deterministic serialization and parser/loader support covering
   source type/id, backend name, capabilities, recording metadata, clock
   domains, timestamp policy and conventions, detailed counters,
   partial/finalized state, and configuration summary. No existing schema
   changes; atomic writing belongs to the later recording waves.
10. Deterministic threading/shutdown tests: normal lifecycle, illegal
    transitions, repeated stop/close, destruction while stopped, stop while
    capturing, backend disconnect/error, queue overflow, sequence gaps,
    timestamp regression/repetition, precedence, repair flags, no delivery
    after shutdown, preview/advisory replacement accounting, recording/
    preview independence, and manifest round-trip. Prefer explicit
    synchronization or deterministic stepping over sleeps.

Non-goals:

- No real Camera or IMU backend, device discovery implementation, recording
  writer, or production acquisition GUI.
- No target detection during capture, M7b online preflight execution,
  provisional Camera calibration, Allan calculation during capture, or live
  artifact generation.
- No PTP, Camera–IMU synchronization, or Camera–IMU extrinsics.
- No stereo or multi-camera support.
- No calibration-math, detector, CLI, artifact-schema, or existing
  session-schema change; no broad application refactor.
- No push.

Acceptance criteria:

- Camera and IMU have separate, bounded source contracts with explicit,
  deterministically tested lifecycle behavior.
- Original timestamps are preserved; selected and repaired timestamps are
  stored separately with status flags.
- Recording delivery cannot lose data silently; loss causes are reported
  separately, and preview/advisory delivery cannot block or corrupt the
  recording path.
- Fake sources reproduce normal, overflow, disconnect, sequence-gap, and
  timestamp-error cases deterministically.
- The `source_manifest.yaml` model is additive and deterministic.
- No real backend or recording implementation is introduced; existing
  Camera, IMU, guided workflow, diagnostics, CLI, and GUI behavior is
  unchanged.
- Full desktop-dev and system-deps suites pass; no generated outputs,
  screenshots, build files, `imgui.ini`, literal `./~`, or local settings
  are committed; working tree is clean after commit.

Special repository state:

- Verify the clean base is `wave/m8a-live-source-architecture` at
  `38c5e006088d1f6ac537a0a8a2ad70f5102aebcc`.
- Preserve M7a–M8a history without rebase, squash, or rewrite.
- Single-camera operation is the only supported camera topology.
- M8a numeric queue sizes, thresholds, and stop timeout are provisional
  policy defaults, not validated hardware values.
- Inspect any repository-local `./~` before removal; never execute
  `rm -rf ~`.

Additional validation:

- Run `bash scripts/check_env.sh` and `cmake --build build/desktop-dev`.
- Run focused tests covering the lifecycle state machine, Camera and IMU
  fake backends, timestamp selection and repair, bounded recording queue,
  latest-value preview/advisory path, sequence and drop accounting, source
  manifest serialization, shutdown and disconnect behavior, and the
  existing Camera and IMU guided workflows.
- Run `ctest --test-dir build/desktop-dev --output-on-failure` and
  `bash scripts/build_and_test.sh system-deps`.
- Use sanitizers/thread tooling only if already supported by the repository;
  no new CI/toolchain dependency.

Documentation:

- Create
  `docs/manual_validation/runs/m8b_live_source_contracts_and_fake_backends.md`.
- Update `docs/architecture/live_source_architecture.md`: recordings remain
  the formal finite datasets; future capture-time target/coverage/advisory
  (camera) and raw/timestamp/sample-quality (IMU) checks are advisory only
  and never create final calibration artifacts; provisional Camera
  calibration is deferred to a later bounded wave; final outputs remain
  deterministic post-capture results. Document implemented contracts,
  lifecycle behavior, timestamp preservation/repair, queue policy, loss
  counters, fake-backend controls, test seams, unvalidated policy values,
  and next-wave boundaries.

Commit title:

feat: add live source contracts and fake backends
