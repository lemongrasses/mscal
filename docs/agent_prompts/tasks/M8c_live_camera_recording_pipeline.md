# M8c live Camera recording pipeline

Wave: M8c

Title: Live Camera recording pipeline

Type: Recording pipeline, recoverable dataset finalization, replay
compatibility, and deterministic validation

Base branch: wave/m8b-live-source-contracts-and-fake-backends

Base commit: c4ddfdf3559a97f6dde656d34f8511cb945aaa95

Create branch: wave/m8c-live-camera-recording-pipeline

Objective:

Implement the live single-Camera recording pipeline on top of the M8b
source contracts and deterministic fake Camera backend: a dedicated writer
thread consumes the loss-sensitive Camera recording delivery path and
produces a finite recorded dataset directly compatible with the existing
image-folder Camera adapter and downstream Detect / preflight / calibration
/ diagnostics workflows. Formal calibration input remains the finalized
recorded dataset; no detector or calibration work runs inside the writer.

Required changes:

1. Camera recording-session component: workspace creation, writer-thread
   ownership, start/stop, consuming Camera envelopes from the M8b recording
   queue, writing image payloads and the timestamp sidecar, accumulating
   recording statistics, partial-session handling, finalization, and
   deterministic cleanup. Acquisition-source lifecycle and recording-session
   lifecycle stay separate; the writer owns no hardware backend.
2. Recording workspace using the managed-workspace convention
   (`…/camera/recording/{images/, timestamps.csv, source_manifest.yaml}`)
   with the actual repository sidecar contract; normalized paths, no
   repository-local output, deterministic filenames, no automatic deletion
   of an existing recording, explicit collision behavior, no literal `./~`.
3. Image writing: one deterministic image file per accepted envelope with a
   stable sequence-derived filename; dimension preservation; payload-size
   and pixel-format validation with attributed rejection; structured error
   when a format cannot be safely encoded; only the bounded formats needed
   for fake-backend validation and adapter compatibility; reuse the existing
   OpenCV imgcodecs dependency, no new media framework.
4. Timestamp sidecar readable by the existing image-folder adapter
   (`filename,timestamp_ns`): selected/normalized timestamps, deterministic
   row ordering, no duplicate filenames, monotonic values (repairs recorded
   by M8b), failed image writes never produce sidecar rows, sidecar and
   image counts agree after finalization. Original device/host/sync
   timestamps summarized in `source_manifest.yaml`.
5. Manifest finalization using `mscal.live_source_manifest.v1`: recording
   state written at start; final state only after writer drain and dataset
   validation; atomic tmp+rename replacement; explicit finalized ("complete"),
   partial, and failed states; received/accepted/written/rejected and loss
   counters with overflow, sequence-gap, backend-loss, invalid-payload,
   timestamp-anomaly, and write-failure attribution; recording start/end
   metadata; workspace and sidecar summary. A crash or interrupted stop
   never leaves a manifest claiming successful finalization.
6. Writer threading and shutdown: writer runs outside GUI and acquisition
   threads; acquisition never blocks indefinitely on disk I/O; normal stop
   drains accepted items; idempotent stop/finalize; deterministic disconnect
   and writer-failure handling; bounded stop; no writes after final
   shutdown; no thread leak or use-after-free; no arbitrary test sleeps.
7. Detailed recording statistics separating backend received, queue
   accepted, overflow rejected, writer consumed, images written, invalid
   payloads, encoding failures, sidecar failures, sequence gaps, backend
   loss, timestamp repeats/regressions/repairs, final image count, and
   partial/finalized status — never one collapsed dropped count.
8. Preview/advisory independence: tests demonstrate replacement does not
   reduce recording output, recording overflow does not corrupt preview,
   the writer consumes only the recording path, and no detector, M7b
   preflight, or provisional-calibration logic is introduced.
9. Keystone replay E2E: FakeLiveCameraSource → recording pipeline →
   finalized recording → existing image-folder adapter (sidecar_csv) →
   dataset inspection; verify frame count, stable order, timestamps,
   dimensions, and sidecar compatibility with no custom replay adapter.
   Do not fabricate detectable calibration targets for coverage.
10. Partial/failure recovery coverage: normal finalize, zero-frame stop,
    queued-frames drain, disconnect, overflow, invalid payload, image-write
    failure, sidecar failure, output-directory collision,
    interrupted/failed finalization, partial-manifest inspection, repeated
    stop/finalize, destruction during/after stop. Partial image data stays
    inspectable; partial recordings are never silently overwritten.
11. Focused unit/E2E tests for workspace layout, filenames, payload
    validation, encoding, sidecar generation, deterministic manifest bytes,
    atomic replacement, writer drain, failure propagation, counters,
    image-folder replay, path independence, and headless no-hardware
    operation, using only small deterministic synthetic images and no
    committed runtime-generated recordings.

Non-goals:

- No real Camera backend, device discovery, GUI capture controls, or live
  preview GUI.
- No online target detection, live M7b preflight, or provisional Camera
  calibration.
- No IMU recording implementation.
- No PTP/clock-synchronization, Camera–IMU synchronization, or Camera–IMU
  calibration.
- No stereo or multi-camera support.
- No detector or calibration-math changes, no existing CLI incompatibility,
  no artifact-schema or session-schema migration, no broad refactor.
- No push.

Acceptance criteria:

- FakeLiveCameraSource records through the new writer pipeline into images,
  a timestamp sidecar, and a finalized `source_manifest.yaml`.
- The existing image-folder adapter reads the recording without a custom
  replay path; order, timestamps, dimensions, and counts are deterministic.
- Partial and failed recordings never claim successful finalization; losses
  and write failures are separately observable.
- Writer shutdown is deterministic and leak-free; preview/advisory delivery
  stays independent.
- No detector, calibration, or GUI capture behavior is added; existing M7
  and M8b functionality is unchanged.
- Full desktop-dev and system-deps suites pass; no generated recordings,
  screenshots, build outputs, `imgui.ini`, literal `./~`, or local settings
  committed; clean tree after commit.

Special repository state:

- Verify the clean base is `wave/m8b-live-source-contracts-and-fake-backends`
  at `c4ddfdf3559a97f6dde656d34f8511cb945aaa95`.
- Preserve M7a–M8b history without rebase, squash, or rewrite.
- Single-camera operation is the only supported topology.
- Current validated baseline: desktop-dev 114/114, system-deps 96/96.
- Numeric queue sizes and timeout values remain provisional until hardware
  validation.
- Inspect any repository-local `./~` before removal; never execute
  `rm -rf ~`.

Additional validation:

- Run `bash scripts/check_env.sh` and `cmake --build build/desktop-dev`.
- Run focused tests covering live Camera contracts, the fake Camera
  backend, the recording writer, workspace/filename generation, sidecar
  compatibility, manifest finalization, partial/failure recovery, drop
  accounting, image-folder replay, preview/recording independence, and
  guided Camera workflow regression.
- Run `ctest --test-dir build/desktop-dev --output-on-failure` and
  `bash scripts/build_and_test.sh system-deps`.
- Repeat the focused live Camera recording tests enough times to detect
  thread-lifecycle flakes.
- Sanitizers only where already supported; no new toolchain dependency.

Documentation:

- Create `docs/manual_validation/runs/m8c_live_camera_recording_pipeline.md`.
- Update `docs/architecture/live_source_architecture.md` with the
  implemented Camera recording flow, workspace structure, image/sidecar
  formats, writer threading, stop/finalization semantics, manifest
  lifecycle, partial-recording guarantee, replay compatibility, loss
  accounting, automated validation, policy values still awaiting hardware
  validation, and M8d/M8e boundaries; mark M8c complete in the roadmap only
  after validation passes.

Commit title:

feat: add live camera recording pipeline
