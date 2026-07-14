# M8c live Camera recording pipeline

Implements the live single-Camera recording pipeline on the M8b contracts:
`CameraRecordingSession` (`sources/live_recording/`) consumes the
loss-sensitive recording queue of an `ILiveCameraSource` on a dedicated
writer thread and produces a finite dataset the **existing** image_folder
adapter reads directly. No real backend, GUI capture controls, detector,
preflight, provisional calibration, or IMU recording was added.

## Implemented behavior

- **Workspace** (caller-supplied directory, by convention
  `/tmp/mscal/<sanitized-session>/camera/recording`; sanitization stays
  with the GUI layer that owns session names):
  `images/frame_<seq10>_<selected_ns>.png` + `timestamps.csv`
  (`filename,timestamp_ns` — the exact existing sidecar contract) +
  `source_manifest.yaml` (`mscal.live_source_manifest.v1`).
- **Image writing** via the repository's existing OpenCV imgcodecs
  dependency (private to the recorder): Gray8 directly, Bgr8 byte-exact,
  Rgb8 converted to BGR; payload size/format validated writer-side with
  attributed rejection; unencodable formats (Yuyv/Mjpeg/Unknown) are a
  structured writer failure, never silent reinterpretation.
- **Sidecar discipline**: rows are appended and flushed only after the
  image file exists; on a sidecar row failure the orphan image is removed,
  so image files and sidecar rows agree even on failure paths; a
  zero-frame recording is a well-formed header-only sidecar.
- **Manifest lifecycle**: `status: recording` written atomically at start
  (recoverable-partial marker); final manifest written atomically
  (tmp + rename) only after writer drain and dataset validation
  (files == rows == written). Final states: `complete`, `partial` (source
  disconnect/Error or validation mismatch), `failed` (writer abort). The
  manifest schema gained the additive `failed` status and an optional
  `writer:` counter block (`writer_consumed`, `items_written`,
  `invalid_payloads`, `encode_failures`, `sidecar_failures`); manifests
  without the block still parse.
- **Partial-recording guarantee**: a crash or interrupted finalization
  leaves `status: recording` on disk — never a false `complete`; partial
  images + matching sidecar rows remain inspectable; `start()` refuses a
  directory that already contains recording data (structured error, no
  deletion, no overwrite).
- **Threading**: the writer blocks on the source queue (`wait_and_pop`),
  so acquisition never blocks on disk I/O — the bounded queue absorbs
  bursts and rejects (counted) when the writer lags. `stop_and_finalize()`
  stops the source, closes the queue, drains at most queue-capacity items,
  joins, and is idempotent (repeated calls report the same outcome);
  destruction while recording finalizes deterministically.
- **Independence**: the writer consumes only the recording path; tests pin
  that preview kept flowing (and retained the newest frame) while the
  recording queue overflowed, and that recording output is unaffected by
  preview/advisory replacement.

## Tests added

- `unit_live_camera_recording` — normal finalize with exact filenames,
  sidecar rows, manifest counters, and recording window; zero-frame stop;
  queued-frame drain at stop; directory collision (pre-existing manifest
  untouched); disconnect → `partial` with inspectable data and refusal to
  overwrite on the next run; overflow attribution
  (received 6 / accepted 2 / overflow 4 / written 2) with independent
  preview; writer-side invalid payload (handcrafted short-payload frame
  pushed into the queue); unencodable MJPEG → `failed` with structured
  error and idempotent repeated finalize; image-write failure (read-only
  images dir), sidecar-write failure (read-only sidecar; orphan image
  removed), and interrupted finalization (read-only recording dir; on-disk
  manifest still honestly says `recording`) — the three permission-based
  cases are skipped when running as root; stop-before-start structured
  error; destruction while recording.
- `unit_live_camera_recording_replay` — **keystone E2E**:
  FakeLiveCameraSource → recording pipeline → existing image_folder
  adapter (`timestamp_source=sidecar_csv`) → `build_camera_diagnostics`.
  Verifies frame count, capture order, nanosecond timestamps, PNG format,
  image dimensions, exact Gray8/Bgr8/Rgb8 pixel bytes through the PNG
  round trip, monotonicity after an M8b timestamp repair, and dataset
  diagnostics (rate, window, no duplicates). No replay-only adapter
  exists.
- `unit_live_source_manifest` extended with `failed`-status and
  writer-counter round-trip coverage plus M8b no-writer-block
  compatibility.

No detectable calibration targets were fabricated; synthetic pattern
images validate the pipeline, not detection.

## Validation record

Observed on 2026-07-14:

- `bash scripts/check_env.sh`: 14 OK, 0 WARN, 0 FAIL.
- `cmake --build build/desktop-dev`: clean under the full warning set.
- `ctest -L live_recording`: 2/2 passed; `ctest -L live_source` (all M8b +
  M8c suites): 8/8 passed and repeated 30× (`--repeat until-fail:30`) with
  no thread-lifecycle flakes.
- Focused regression (guided Camera/IMU workflow, image-folder adapter,
  camera diagnostics, dataset preflight): 6/6 passed.
- `ctest --test-dir build/desktop-dev --output-on-failure`: 116/116 passed
  (114 baseline + 2 new).
- `bash scripts/build_and_test.sh system-deps`: 98/98 passed (96 baseline
  + 2 new; OpenCV located via the system config in the degraded profile).
- No sanitizer runs (opt-in flags only in this repository; no new
  toolchain dependency introduced).

## Policy values still awaiting real hardware validation

- Recording queue capacities (camera 64 frames default).
- The M8a 5 s acquisition stop timeout: not implemented here — writer stop
  is bounded by draining a bounded queue; the device-read timeout becomes
  implementable and testable with a real backend (M8f).
- PNG encode throughput at real frame rates (writer-lag warnings are an
  M8e GUI concern; drop accounting already exists).

## Boundaries for M8d and M8e

- M8d: IMU recording pipeline — canonical `imu.csv` + manifest in
  `imu/recording/`, imu_csv replay E2E, same session/finalization shape.
- M8e: guided GUI capture integration — source selection, live status from
  `CameraRecordingStats`/manifest, readiness handoff into the existing
  guided flow, headless capture smoke flags, and the
  `/tmp/mscal/<session>/camera/recording` wiring via the existing managed
  workspace + sanitizer.
- No GUI, IMU-recording, or real-backend code was touched in M8c; existing
  M7 and M8b behavior is unchanged.
