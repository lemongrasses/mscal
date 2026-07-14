# M8d live IMU recording pipeline

Wave: M8d

Title: Live IMU recording pipeline

Type: Recording pipeline, recoverable dataset finalization, replay
compatibility, and deterministic validation

Base branch: wave/m8c-live-camera-recording-pipeline

Base commit: ede49070e7951202e3ff7d4cd815c5fd289123a4

Create branch: wave/m8d-live-imu-recording-pipeline

Objective:

Implement the live six-axis IMU recording pipeline on top of the M8b source
contracts and deterministic fake IMU backend: a dedicated writer thread
consumes the loss-sensitive IMU recording delivery path and produces a
finite canonical IMU dataset directly compatible with the existing IMU CSV
loader, raw preview, guided IMU workflow, and imu-calibrate command.
Capture-time preview/advisory paths remain separate and may be lossy; the
finalized recording remains the formal input to Allan calibration; no Allan
calculation or calibration logic runs inside the recording writer.

Required changes:

1. IMU recording-session component: explicit recording directory, writer-
   thread ownership, start/stop/drain/finalize/deterministic cleanup,
   consuming the M8b IMU recording queue, writing canonical IMU CSV rows,
   accumulating detailed recording statistics, partial and failed session
   handling. Acquisition-source lifecycle and recording-session lifecycle
   stay separate; the writer owns no hardware backend. The recorder accepts
   an explicit recording directory; M8e connects it to the managed GUI
   workspace.
2. Recording workspace at `…/imu/recording/{imu.csv, source_manifest.yaml}`:
   normalized paths, deterministic output, no repository-local output,
   refuse to overwrite an existing non-empty recording, preserve partial
   recordings, no literal `./~` creation.
3. Canonical IMU CSV using the exact contract the existing IMU CSV loader
   and guided workflow already recognize: header
   `timestamp_ns,wx,wy,wz,ax,ay,az`, selected normalized timestamp in
   nanoseconds, gyro in rad/s, acceleration in m/s², deterministic row
   order, finite-value validation, no silent unit reinterpretation, failed
   or rejected samples never produce successful rows, finalized row count
   equals the manifest written count. Preserve original device, host, and
   synchronized timestamp information in `source_manifest.yaml`.
4. Timestamp handling: reuse M8b timestamp selection and repair; original
   timestamps remain unchanged; repaired selected timestamps are written to
   `imu.csv`; timestamp repeat/regression/repair/overflow events remain
   visible in manifest statistics; finalized CSV timestamps satisfy the
   existing loader's monotonicity requirements; no synchronization or PTP
   implementation.
5. Source manifest lifecycle using `mscal.live_source_manifest.v1`:
   recoverable on-disk states recording/complete/partial/failed; initial
   recording manifest written atomically; complete only after queue drain,
   writer success, and dataset validation; disconnect or incomplete source
   termination produces partial where data remains usable; writer failure
   produces failed; a crash or interrupted finalization never leaves a
   false complete state. Detailed counters: backend received, queue
   accepted, queue overflow rejected, writer consumed, rows written, invalid
   samples, CSV write failures, sequence gaps, backend-reported losses,
   timestamp anomalies and repairs. Extend the additive writer counter block
   only if necessary and remain backward-compatible with M8c manifests.
6. Threading and shutdown: dedicated writer thread; acquisition never blocks
   indefinitely on disk I/O; normal stop drains accepted samples; repeated
   stop/finalize is idempotent; deterministic source-disconnect handling;
   deterministic writer-failure propagation; no writes after shutdown; no
   leaked threads or use-after-free; tests use explicit synchronization
   rather than arbitrary sleeps.
7. Preview and advisory independence: demonstrate preview/advisory
   replacement does not reduce recorded row count, recording overflow does
   not corrupt preview delivery, the writer consumes only the recording
   queue, and no raw-preview GUI, Allan, calibration, or advisory algorithm
   is added in this wave.
8. Replay compatibility keystone E2E: FakeLiveImuSource → IMU recording
   pipeline → finalized `imu.csv` → existing IMU CSV loader → raw six-axis
   data model; verify sample count, stable sequence order, timestamps,
   canonical units, exact deterministic values, repaired monotonic
   timestamps, no replay-only adapter. Where practical, run the existing
   imu-calibrate workflow on the recording and verify that the same
   deterministic input produces valid Allan artifacts, without altering
   Allan logic or expected outputs.
9. Partial and failure recovery coverage: normal complete recording,
   zero-sample stop, queued-sample drain, source disconnect, queue
   overflow, invalid or non-finite sample, CSV open/write/flush failure,
   output-directory collision, interrupted finalization, partial manifest
   parsing, repeated stop/finalize, destruction during and after recording.
   Document whether partial `imu.csv` data remains loadable and under what
   conditions.
10. Focused unit and E2E tests for workspace layout, canonical CSV header
    and rows, timestamp conversion and repair, finite-value and unit
    validation, deterministic manifest serialization, atomic manifest
    replacement, writer drain and shutdown, failure propagation, detailed
    counters, replay through the existing IMU loader, preview/recording
    independence, headless no-hardware operation, and M8c Camera recording
    regression, using only small deterministic synthetic signals and no
    committed generated recordings.

Non-goals:

- No real IMU backend, serial/UDP/vendor SDK integration, or device
  discovery.
- No GUI capture controls or live raw-preview GUI integration.
- No online Allan calculation, calibration-math, or noise-model changes.
- No Camera recording changes, no PTP or Camera–IMU synchronization, no
  Camera–IMU extrinsics.
- No stereo or multi-camera support.
- No existing CLI incompatibility, no artifact/session-schema migration, no
  broad refactor.
- No push.

Acceptance criteria:

- FakeLiveImuSource records successfully through the new writer.
- Successful output contains canonical `imu.csv` and finalized
  `source_manifest.yaml`.
- The existing IMU CSV loader reads the recording without a custom replay
  path.
- Sample order, timestamps, values, units, and counts are deterministic.
- Partial and failed recordings never claim complete status.
- Recording loss and writer failure causes remain separately observable.
- Writer shutdown is deterministic and leak-free.
- Preview/advisory delivery remains independent.
- Existing Camera recording, guided Camera/IMU workflows, CLI, calibration,
  and diagnostics remain unchanged.
- Full desktop-dev and system-deps suites pass.
- No generated recordings, screenshots, build outputs, `imgui.ini`, literal
  `./~`, or local settings committed. Working tree is clean after commit.

Special repository state:

- Verify the clean base is `wave/m8c-live-camera-recording-pipeline` at
  `ede49070e7951202e3ff7d4cd815c5fd289123a4`.
- Preserve M7a–M8c history without rebase, squash, or rewrite.
- Current validated baseline: desktop-dev 116/116, system-deps 98/98.
- Queue capacities and timeout values remain provisional pending hardware
  validation.
- Inspect any repository-local `./~` before removal; never execute
  `rm -rf ~`.

Additional validation:

- Run `bash scripts/check_env.sh` and `cmake --build build/desktop-dev`.
- Run focused tests covering live IMU source contracts, the fake IMU
  backend, the IMU recording writer, canonical CSV output, source-manifest
  finalization, partial/failure recovery, detailed loss accounting, replay
  through the existing IMU loader, optional imu-calibrate replay,
  preview/recording independence, M8c Camera recording regression, and
  guided IMU workflow regression.
- Run `ctest --test-dir build/desktop-dev --output-on-failure` and
  `bash scripts/build_and_test.sh system-deps`.
- Repeat the focused live IMU recording tests enough times to detect
  thread-lifecycle flakes.

Documentation:

- Create `docs/manual_validation/runs/m8d_live_imu_recording_pipeline.md`.
- Update `docs/architecture/live_source_architecture.md` with the
  implemented IMU recording flow, canonical CSV format and units, writer
  threading, timestamp handling, manifest lifecycle, partial-recording
  guarantees, replay compatibility, loss accounting, automated validation,
  provisional policy values, and the M8e boundary; mark M8d complete in the
  roadmap only after validation passes.

Commit title:

feat: add live imu recording pipeline
