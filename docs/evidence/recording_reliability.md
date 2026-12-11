# Recording reliability (2026-12-11)

Design: `docs/devices.md` "Reliability" (schema `mscal.capture/2`). All evidence here is from the **simulated rig
and synthetic frames on the development PC** (x86_64, AMD Ryzen 9 5950X, 16 cores, local SSD). No hardware was
used; no Jetson timing is claimed.

## Faults injected (tests, `tests/unit/test_devices.cpp`, `tests/e2e/test_record_recover.py`)

| Fault | How | Result (observed) |
|---|---|---|
| Process killed | child process recording the simulated rig in real time, `SIGKILL` after 1.5 s; flush interval 0.25 s | manifest left at `recording`; import refused (`dataset.interrupted`); `recover` kept 258 IMU / 26 camera rows; last kept IMU row 0.17–0.22 s before the kill (6 runs; bound: one flush interval); while alive: in progress, recover and import refused; imports as `interrupted` |
| Same through the CLI | `mscal record --mock --realtime`, `SIGKILL` after 2 s (default 1 s flush) | `record check` exit 3; import refused; `record recover` → 402 IMU / 40 camera rows, consistent; import notes "interrupted and recovered"; second recover refused |
| Write failure (file too large) | child process with `RLIMIT_FSIZE` 64 KiB, `SIGXFSZ` ignored | first failed row stops the recording (`failed`, `error` names the stream); `write_errors` 1; 1691 samples counted as dropped after the stop; every stream's counts add up; `recover` recounts from the files; imports as `failed` |
| Image that cannot be written | frame 13 of 30 of the wrong size, 3 encoder threads | `failed`; rows of frames 1–12 in order; 1 write error, 17 dropped after the stop (50 runs: no flake) |
| Cut rows / files (deterministic) | a cut IMU row, a row whose image is missing, a cut PNG, an image without a row | `check` reports each; `recover` drops the 3 rows, keeps the orphan file (reported), recounts |
| Disk filling | free-space probe falls below `min_free_bytes` once 200 kB of IMU rows are written | stops cleanly (`stopped`, `stop_reason`), no write error, consistent, imports as `stopped`; below the limit at start: refused (`record.space`) |

## Writer throughput (measurement, `Devices.DISABLED_WriterThroughputAtCameraResolutions`)

40 frames pushed as fast as the recorder takes them, PNG to the local SSD. "Scene" = a blurred checkerboard with a
gradient plus Gaussian noise σ 3 (a stand-in for a real image); "noise" = uniform noise (worst case for PNG).
"Default" = `cv::imwrite` without parameters, OpenCV 4.5's own fast path (the recorder before this work, and its
default again: `png_compression = -1`); "level 1" = an explicit zlib level 1, which OpenCV 4.5 writes ≈ 2× slower
(also checked with python3-opencv 4.5.4 directly, single thread, 5 MP scene: mono8 22.2 vs 8.9 fps, bgr8 7.3 vs
4.2 fps). The rig camera's resolution is not confirmed (`docs/timing.md`); 1920×1200 and 2448×2048 bracket common
GigE models.

| Frame (scene) | Default, 1 thread (= the recorder before) | Default, 4 encoder threads (now) | Level 1, 4 threads | MB / frame (default) |
|---|---|---|---|---|
| 1920×1200 mono8 | 45.6 fps | 173.3 fps | 85.5 fps | 1.3 |
| 1920×1200 **bgr8** | 16.4 fps | 61.7 fps | 40.0 fps | 3.8 |
| 2448×2048 mono8 | 22.6 fps | 85.6 fps | 42.4 fps | 2.7 |
| 2448×2048 **bgr8** | 8.0 fps | 29.6 fps | 19.5 fps | 7.6 |
| 1920×1200 mono8, noise | — | 201.0 fps | — | 2.3 |
| 2448×2048 mono8, noise | — | 90.6 fps | — | 5.0 |

Reading:
- Mono8: the recorder before this work kept up with 20 Hz on this desktop (22.6 fps at 5 MP, a thin margin);
  the encoder pool gives ≈ 4× (85.6 fps).
- **bgr8** (what the pylon backend delivers for a Bayer/colour camera, converted on the host, `pylon_device.cpp`;
  the ROS 2 recordings carry `bayer_bggr8`): one thread could not keep 20 Hz at either size (16.4 / 8.0 fps); with
  4 encoder threads 61.7 / 29.6 fps here, i.e. ≈ 1.5× margin at 5 MP on this desktop. Disk: ≈ 150 MB/s at 5 MP,
  20 Hz.
- (Correction of the first version of this note: its "before" column was measured with the explicit level 1 the
  first rewrite had introduced, not with the recorder before; the conclusion "one thread cannot keep a 20 Hz mono
  camera above ≈ 2 MP" was wrong.)
- A Jetson core is several times slower than this one: the margin there is **not known** until this measurement
  runs on the device (it needs no camera: the test feeds synthetic frames).

Open points (not changed here):
- **Recommendation for a Bayer camera above ≈ 2 MP:** record the raw Bayer frame (one byte per pixel, written as
  mono8, with the pattern in the stream's metadata) and demosaic when reading, instead of converting to BGR on the
  grab thread: a third of the bytes, the mono8 speeds above. That changes the pylon backend's pixel path and the
  readers, so it waits for the camera model and pixel format (`docs/timing.md` item 1).
- `encoder_threads` is capped at 4 by default; a Jetson with 6–12 cores may set more.
- The Jetson's storage write speed at 50–150 MB/s sustained.

## Durability (design; the power-loss part is untested)

- Process crash (SIGKILL, tested): at most one flush interval of rows is lost (measured 0.17–0.22 s for 0.25 s).
- Power loss (not testable here): at every flush the CSV files are `fdatasync`'ed and the manifest is written
  atomically with `fsync` of the file and its directory, so rows up to the last flush should be on the disk;
  image files are not synced (a cut or missing image drops its row in `recover`). Not verified on real hardware.
- A recording in progress holds an exclusive `flock` on `mav0/` (released by the kernel when the process ends,
  also on SIGKILL): `check` reports it as in progress, `recover` and import refuse it (tested while the child
  records).
