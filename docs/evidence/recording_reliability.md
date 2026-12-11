# Recording reliability (2026-12-11)

Design: `docs/devices.md` "Reliability" (schema `mscal.capture/2`). All evidence here is from the **simulated rig
and synthetic frames on the development PC** (x86_64, AMD Ryzen 9 5950X, 16 cores, local SSD). No hardware was
used; no Jetson timing is claimed.

## Faults injected (tests, `tests/unit/test_devices.cpp`, `tests/e2e/test_record_recover.py`)

| Fault | How | Result (observed) |
|---|---|---|
| Process killed | child process recording the simulated rig in real time, `SIGKILL` after 1.5 s; flush interval 0.25 s | manifest left at `recording`; import refused (`dataset.interrupted`); `recover` kept 258 IMU / 26 camera rows; last kept IMU row 0.217–0.220 s before the kill (3 runs; bound: one flush interval); imports as `interrupted` |
| Same through the CLI | `mscal record --mock --realtime`, `SIGKILL` after 2 s (default 1 s flush) | `record check` exit 3; import refused; `record recover` → 402 IMU / 40 camera rows, consistent; import notes "interrupted and recovered"; second recover refused |
| Write failure (file too large) | child process with `RLIMIT_FSIZE` 64 KiB, `SIGXFSZ` ignored | first failed row stops the recording (`failed`, `error` names the stream); `write_errors` 1; 1691 samples counted as dropped after the stop; every stream's counts add up; `recover` recounts from the files; imports as `failed` |
| Image that cannot be written | frame 13 of 30 of the wrong size, 3 encoder threads | `failed`; rows of frames 1–12 in order; 1 write error, 17 dropped after the stop (50 runs: no flake) |
| Cut rows / files (deterministic) | a cut IMU row, a row whose image is missing, a cut PNG, an image without a row | `check` reports each; `recover` drops the 3 rows, keeps the orphan file (reported), recounts |
| Disk filling | free-space probe falls below `min_free_bytes` once 200 kB of IMU rows are written | stops cleanly (`stopped`, `stop_reason`), no write error, consistent, imports as `stopped`; below the limit at start: refused (`record.space`) |

## Writer throughput (measurement, `Devices.DISABLED_WriterThroughputAtCameraResolutions`)

40 mono8 frames pushed as fast as the recorder takes them, PNG to the local SSD. "Scene" = a blurred checkerboard
with a gradient plus Gaussian noise σ 3 (a stand-in for a real image); "noise" = uniform noise (worst case for PNG).
The rig camera's resolution is not confirmed (`docs/timing.md`); 1920×1200 and 2448×2048 bracket common GigE models.

| Frame | PNG level | One writer thread (before) | 4 encoder threads (after) | MB / frame |
|---|---|---|---|---|
| 1920×1200 scene | 1 | 22.7 fps | 84.5 fps | 1.4 |
| 1920×1200 noise | 1 | 16.1 fps | 60.9 fps | 2.3 |
| 1920×1200 scene | 0 | 53.1 fps | 191.6 fps | 2.3 |
| 2448×2048 scene | 1 | 11.0 fps | 41.8 fps | 2.8 |
| 2448×2048 noise | 1 | 7.4 fps | 28.7 fps | 5.0 |
| 2448×2048 scene | 0 | 24.9 fps | 94.3 fps | 5.0 |
| 1920×1200 scene, **bgr8** | 1 | — | 41.2 fps | 2.2 |
| 2448×2048 scene, **bgr8** | 1 | — | 19.6 fps | 4.4 |
| 2448×2048 scene, **bgr8** | 0 | — | 35.0 fps | 15.1 |

Reading:
- With one writer thread a 20 Hz camera above ≈ 2 MP would have dropped frames even on this desktop CPU. With the
  encoder pool there is a ≥ 2× margin for **mono8** at 5 MP here.
- The pylon backend converts a Bayer (colour) camera to **bgr8** on the host (`pylon_device.cpp`; the ROS 2
  recordings carry `bayer_bggr8`). Three bytes per pixel: at 5 MP that is 19.6 fps at PNG level 1 here, already
  below 20 Hz before any Jetson slowdown; level 0 reaches 35 fps but writes 15 MB/frame (≈ 300 MB/s at 20 Hz).
- A Jetson core is several times slower than this one: its margin is **not known** until this measurement runs on
  the device (it needs no camera: the test feeds synthetic frames).

Open points (not changed here):
- **Recommendation for a Bayer camera above ≈ 2 MP:** record the raw Bayer frame (one byte per pixel, as mono8 PNG,
  with the pattern in the stream's metadata) and demosaic when reading, instead of converting to BGR on the grab
  thread. That changes the pylon backend's pixel path and the readers (images of a Bayer stream decoded on read),
  so it waits for the camera model and pixel format (`docs/timing.md` item 1).
- `encoder_threads` is capped at 4 by default; a Jetson with 6–12 cores may set more.
- The Jetson's storage write speed at 28–300 MB/s sustained.
