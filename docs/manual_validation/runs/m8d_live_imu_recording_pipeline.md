# M8d live IMU recording pipeline

Implements the live six-axis IMU recording pipeline on the M8b contracts:
`ImuRecordingSession` (`sources/live_recording/`) consumes the
loss-sensitive recording queue of an `ILiveImuSource` on a dedicated writer
thread and produces a finite canonical dataset the **existing** imu_csv
adapter reads directly. No real backend, GUI capture controls, Allan
calculation, calibration-math, noise-model, or Camera recording change was
added.

## Implemented behavior

- **Workspace** (caller-supplied directory, by convention
  `/tmp/mscal/<sanitized-session>/imu/recording`; sanitization stays with
  the GUI layer that owns session names, M8e):
  `imu.csv` (header `timestamp_ns,wx,wy,wz,ax,ay,az,device_timestamp_ns` —
  the canonical columns the existing imu_csv adapter recognizes, plus an
  additive audit column) + `source_manifest.yaml`
  (`mscal.live_source_manifest.v1`).
- **Canonical CSV**: one row per accepted sample, written with `%.17g`
  formatting so every gyro/accel value round-trips the IEEE-754 double
  bit-exactly; `timestamp_ns` is the selected/repaired session time (rad/s
  and m/s² units are never reinterpreted); `device_timestamp_ns` preserves
  the original device timestamp for audit and is blank when the backend
  provided none — the imu_csv adapter already tolerates and ignores
  unrecognized columns (§5.4 of the architecture doc), so no adapter or
  schema change was needed to add it.
- **Timestamp handling**: reuses the M8b `LiveTimestampSelector` untouched;
  repaired, monotonic session time is what lands in `timestamp_ns`, the
  original `t_device_ns` is preserved verbatim in the audit column, and
  repeat/regression/repair/overflow counts surface in the manifest's
  `counters:` block exactly as the source reports them.
- **Manifest lifecycle**: `status: recording` written atomically at start
  (recoverable-partial marker); final manifest written atomically
  (tmp + rename) only after writer drain and dataset validation (csv rows
  == written). Final states: `complete`, `partial` (source disconnect/Error
  or validation mismatch), `failed` (writer abort). Reuses the M8c
  `LiveRecordingWriterCounters` block unchanged (`writer_consumed`,
  `items_written`, `invalid_payloads`, `encode_failures`,
  `sidecar_failures`) — IMU maps a non-finite writer-side rejection onto
  `invalid_payloads` and a CSV write/flush failure onto `sidecar_failures`;
  `encode_failures` stays 0 for IMU (there is no encodable-format concept
  for six doubles). Manifests are fully backward-compatible with M8c: the
  shared schema, status constants, and writer-counter shape are untouched,
  `source_type` was already validated as `"camera" | "imu"` by the M8b
  parser.
- **Partial-recording guarantee**: a crash or interrupted finalization
  leaves `status: recording` on disk — never a false `complete`; partial
  CSV rows remain inspectable and loadable by the existing imu_csv adapter
  as long as the header row was flushed (always true once `start()`
  returns `ok()`, since the header is written before the manifest); a
  session refuses to overwrite a directory that already holds `imu.csv` or
  `source_manifest.yaml` (structured error, no deletion).
- **Threading**: the writer blocks on the source queue (`wait_and_pop`), so
  acquisition never blocks on disk I/O — the bounded queue absorbs bursts
  and rejects (counted) when the writer lags. `stop_and_finalize()` stops
  the source, closes the queue, drains at most queue-capacity items, joins,
  and is idempotent (repeated calls report the same outcome); destruction
  while recording finalizes deterministically.
- **Independence**: the writer consumes only the recording path; tests pin
  that preview kept flowing (and retained the newest sample) while the
  recording queue overflowed, and that recorded row count is unaffected by
  preview/advisory replacement. No raw-preview GUI, Allan, calibration, or
  advisory algorithm was added.

## Tests added

- `unit_live_imu_recording` — normal finalize with exact canonical CSV rows
  (bit-exact `%.17g` round trip), manifest counters, and recording window;
  zero-sample stop; queued-sample drain at stop; directory collision
  (pre-existing manifest untouched); disconnect → `partial` with
  inspectable data and refusal to overwrite on the next run; overflow
  attribution (received 6 / accepted 2 / overflow 4 / written 2) with
  independent preview; writer-side non-finite sample (handcrafted NaN
  sample pushed directly into the queue, bypassing the fake's own
  finite-value gate); CSV write failure (read-only `imu.csv`) and
  interrupted finalization (read-only recording dir; on-disk manifest
  still honestly says `recording`) — both permission-based cases are
  skipped when running as root; stop-before-start structured error;
  destruction while recording.
- `unit_live_imu_recording_replay` — **keystone E2E**: FakeLiveImuSource →
  recording pipeline → finalized `imu.csv` → existing imu_csv adapter
  (`load_imu_dataset`) → canonical `ImuDataset`. Verifies sample count,
  stable capture order, nanosecond timestamps, exact deterministic
  gyro/accel values (linear ramp), canonical unit inference (`ns`),
  monotonicity after an M8b timestamp repair, a host-only timestamp policy
  round trip (no device timestamps at all), and dataset diagnostics
  (sample count, rate, no duplicates). No replay-only adapter exists.

No synthetic noise model was added to `FakeLiveImuSource` or to any
production code; the manual imu-calibrate check below hand-crafted noisy
samples only in a throwaway, uncommitted validation script pushed directly
into the recording queue (the same `try_push` seam the invalid-payload unit
test already uses), and it was deleted after the check.

## Manual imu-calibrate replay check (not an automated test)

Task guidance asked to run the existing `imu-calibrate` workflow on a
recording "where practical" and confirm it produces valid Allan artifacts,
without altering Allan logic or expected outputs. `FakeLiveImuSource`
itself only produces a deterministic linear ramp or a constant value (M8b),
which is not statistically meaningful Allan-variance input, so committing
an automated test built on it would either fabricate a noise model (out of
scope) or reliably fail the quality gate for reasons unrelated to the
recording pipeline. Mirroring the M8c precedent of not fabricating
detectable calibration targets for test coverage, this check was done
**manually, once, and not committed**:

1. A throwaway script pushed 20 000 samples (100 s @ 200 Hz) of seeded
   Gaussian noise (`std::mt19937_64` fixed seed) directly into a
   `FakeLiveImuSource` recording queue via the same `try_push` seam the
   `unit_live_imu_recording` invalid-payload case uses, then drove them
   through the real `ImuRecordingSession` writer/finalize path.
2. `mscal-cli imu-calibrate --imu <recording>/imu.csv --imu-format csv
   --sensor-id imu0 --profile default` → quality gate **failed**
   (`allan_fit_incomplete`, gyro x): a 100 s window is long enough for a
   white-noise-slope fit but not for the default profile's full N/K/B fit,
   an expected property of Allan-variance statistics for a short window,
   not a defect in the recording pipeline.
3. Same input, `--profile relaxed` → **`passed_with_warnings`**, with all
   the usual artifacts written unmodified (`result.yaml`, `quality.yaml`,
   `diagnostics.yaml`, `allan_curve.csv`, `allan_noise_summary.csv`,
   `artifacts.yaml`) from the completely unmodified `imu-calibrate`
   command. This confirms the recorded `imu.csv` is a fully valid
   `imu-calibrate` input end to end; no Allan logic, quality-gate
   threshold, or expected output was touched to get this result.

The throwaway script and its build target were deleted before staging;
nothing from this check is part of the commit.

## Validation record

Observed on 2026-07-15:

- `bash scripts/check_env.sh`: 14 OK, 0 WARN, 0 FAIL.
- `cmake --build build/desktop-dev`: clean, first-attempt build.
- `ctest -L live_source` (all M8b + M8c + M8d suites): 10/10 passed and
  repeated 30× (`--repeat until-fail:30`) with no thread-lifecycle flakes.
- Focused regression (guided IMU workflow, IMU calibration execution hook):
  2/2 passed.
- `ctest --test-dir build/desktop-dev --output-on-failure`: 118/118 passed
  (116 baseline + 2 new).
- `bash scripts/build_and_test.sh system-deps`: 100/100 passed (98 baseline
  + 2 new).
- No sanitizer runs (opt-in flags only in this repository; no new
  toolchain dependency introduced).

## Policy values still awaiting real hardware validation

- Recording queue capacity (IMU 16384 samples default, from M8b).
- The M8a 5 s acquisition stop timeout: not implemented here — writer stop
  is bounded by draining a bounded queue; the device-read timeout becomes
  implementable and testable with a real backend (M8g).
- IMU sample-rate/throughput headroom at real device rates (writer-lag
  warnings are an M8e GUI concern; drop accounting already exists).

## M8e boundary

- M8e: guided GUI capture integration — source selection, live status from
  `ImuRecordingStats`/manifest, readiness handoff into the existing guided
  IMU flow, headless capture smoke flags, and the
  `/tmp/mscal/<session>/imu/recording` wiring via the existing managed
  workspace + sanitizer (mirroring the Camera-side M8e wiring for
  `CameraRecordingStats`).
- No GUI or real-backend code was touched in M8d; existing M7, M8b, and
  M8c behavior is unchanged.
