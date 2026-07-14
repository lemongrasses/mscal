# M8b live-source contracts and deterministic fake backends

Implements the M8a foundational layer: sensor-specific live Camera and IMU
source contracts, the deterministic lifecycle, timestamp selection and
repair, bounded loss-accounted delivery, the lossy preview/advisory seam,
the additive `mscal.live_source_manifest.v1` model, and deterministic fake
backends. No real hardware access, recording writers, GUI capture controls,
detection, or Allan processing were added.

## What was built

New libraries (see
[`../../architecture/live_source_architecture.md`](../../architecture/live_source_architecture.md)
§15 for the design-to-code map):

- `sources/live_common/` (`mscal::sources::live_common`) — lifecycle enum +
  strict transition table, `LiveTimestampSelector` (sync > device > host,
  originals preserved, monotonic repair with flag/reason/counters, int64
  overflow clamping, no wall-clock dependence), `BoundedDeliveryQueue<T>`
  (fixed capacity, reject newest, non-blocking producer, FIFO, counted
  overflow/closed rejections), `LatestValueSlot<T>` (lossy, replacement
  counted), `LiveCameraFrame`/`LiveImuSample` envelopes,
  `ILiveCameraSource`/`ILiveImuSource` contracts, per-sensor capability
  structs, `LiveSourceStats` with separated loss causes, and the manifest
  model with a byte-deterministic serializer plus validating parser/loader.
- `sources/live_fakes/` (`mscal::sources::live_fakes`) —
  `FakeLiveCameraSource` / `FakeLiveImuSource`: permit-stepped deterministic
  production on a real acquisition thread, scripted device/host/sync clocks,
  and scripted faults (sequence gaps, timestamp repeats/regressions,
  backend-reported drops, invalid payloads/samples, disconnect, open/start
  failures, overflow via small queue capacities). Payloads are tiny
  synthetic patterns; no fixtures were committed.

Delivery is bounded-queue/slot based rather than callback based; "no
callback after shutdown" holds because stop() joins the acquisition thread
before returning. Recording, preview, and advisory are three independent
paths: preview/advisory can never backpressure or corrupt recording, and
their replacement counts are visible. The recordings remain the formal
finite datasets; future advisory checks (camera target/coverage, IMU
raw/timestamp/sample quality) are operator hints only and never produce
calibration artifacts. Provisional Camera calibration stays deferred to a
later bounded wave.

## Tests added

Six unit suites (`ctest -L live_source`), all deterministic — stepping and
scripted clocks instead of sleeps; the only timeouts are 30 s failsafes that
fire solely on real bugs:

- `unit_live_source_state` — legal/illegal transition table.
- `unit_live_timestamp` — precedence, repeat/regression repair with
  preserved originals, overflow clamping, interval clamping, determinism,
  reset, name/parse round-trips.
- `unit_live_delivery` — queue FIFO/capacity/reject-newest/close-drain
  semantics with separated counters; slot replacement accounting;
  cross-thread close wakeup.
- `unit_live_fake_camera` / `unit_live_fake_imu` — normal lifecycle with
  exact envelope contents; illegal transitions as structured errors;
  repeated stop/close idempotence; stop while capturing; no delivery after
  shutdown; destruction while capturing and while stopped; disconnect →
  Error → safe stop → reset → recapture; injected open/start failures;
  queue overflow with recording/preview independence; sequence-gap,
  backend-drop, and invalid-payload attribution; host-fallback and
  sync-precedence timestamping; canonical IMU units.
- `unit_live_source_manifest` — byte-identical serialization, full
  round-trip (re-serialization reproduces exact bytes), partial-status
  manifests, schema mismatch, missing counters, invalid enumerations, file
  loader and IoError path.

## Validation record

Observed on 2026-07-14:

- `bash scripts/check_env.sh`: 14 OK, 0 WARN, 0 FAIL.
- `cmake --build build/desktop-dev`: passed (new libraries compile clean
  under the full `-Wall -Wextra -Wconversion ...` warning set).
- `ctest --test-dir build/desktop-dev -L live_source --output-on-failure`:
  6/6 passed; also repeated 25× (`--repeat until-fail:25`) with no flakes.
- Focused regression: guided Camera/IMU workflow, IMU CSV, image-folder
  adapter, and session-file tests: 6/6 passed.
- `ctest --test-dir build/desktop-dev --output-on-failure`: 114/114 passed
  (108 pre-existing + 6 new).
- `bash scripts/build_and_test.sh system-deps`: 96/96 passed (90
  pre-existing + 6 new; the layer needs only yaml-cpp and threads, so it
  builds in the degraded no-vcpkg profile).

No sanitizer runs: ASan/UBSan exist as opt-in build flags in this
repository but are not part of the validated suites; no new CI/toolchain
dependency was introduced.

## Policy values that remain unvalidated proposals

- Recording queue capacities: camera 64 frames, IMU 16384 samples.
- Timestamp-repair nominal intervals (per-script frame/sample interval).
- The M8a 5 s stop timeout: not yet exercised — fakes stop
  deterministically; a real bounded stop timeout becomes testable with real
  backends (M8f/M8g).

## Next-wave boundaries

- M8c/M8d own the recording writers: on-disk `camera/recording/` and
  `imu/recording/` layouts, atomic manifest finalization, and the keystone
  replay-through-existing-adapters E2E tests.
- M8e owns GUI capture integration and headless capture smoke flags; live
  GUI controls stay absent until then.
- M8f/M8g own real backends, device discovery, capability-registry build
  flags, and hardware validation.
- Existing Camera, IMU, guided workflow, diagnostics, CLI, and GUI behavior
  is unchanged in M8b; the new libraries are linked only by their unit
  tests.
