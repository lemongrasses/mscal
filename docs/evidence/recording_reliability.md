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

## Writer throughput (measurement)

Measured with a disabled unit test that has since become the standalone `mscal-bench-recording` (2026-12-15: in the
package, with a disk test and a sustained run; `docs/release-candidate.md`, B4).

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
- **bgr8** (what the pylon backend delivered for a Bayer/colour camera until 2026-12-15, converted on the host; now
  raw, below; the ROS 2 recordings carry `bayer_bggr8`): one thread could not keep 20 Hz at either size (16.4 / 8.0 fps); with
  4 encoder threads 61.7 / 29.6 fps here, i.e. ≈ 1.5× margin at 5 MP on this desktop. Disk: ≈ 150 MB/s at 5 MP,
  20 Hz.
- (Correction of the first version of this note: its "before" column was measured with the explicit level 1 the
  first rewrite had introduced, not with the recorder before; the conclusion "one thread cannot keep a 20 Hz mono
  camera above ≈ 2 MP" was wrong.)
- A Jetson core is several times slower than this one: the margin there is **not known** until `mscal-bench-recording`
  runs on the device (it needs no camera).

Open points:
- `encoder_threads` is capped at 4 by default; a Jetson with 6–12 cores may set more.
- The Jetson's storage write speed at 50–150 MB/s sustained.

### The standalone benchmark on the development PC (2026-12-15, desktop in use)

`mscal-bench-recording --minutes 2` (60 frames per peak case, default PNG path; `behind` was added after this run):

| Frame | mono8, 1 / 4 threads | raw `bayer_bggr8`, 1 / 4 | bgr8, 1 / 4 |
|---|---|---|---|
| 1920×1200 | 48 / 177 fps | 44 / 169 fps | 14 / 55 fps |
| 2448×2048 | 21 / 83 fps | 21 / 80 fps | 6.5 / 25 fps |

Disk 922 MB/s (2 GiB, `fdatasync` included). Sustained 2448×2048 `bayer_bggr8` at 20 fps for 2 min: 2400 of 2400
frames on the disk, none dropped, 91 MB/s. These are the figures to hold the Jetson's against, nothing more.

## Raw Bayer instead of BGR (2026-12-15, owner decision; simulated and replayed data)

Same measurement, a colour scene (channel responses 0.45 / 0.8 / 1.0 of the scene above) recorded as the raw mosaic
(now) and converted to BGR at capture (before); default PNG path:

| Frame | raw `bayer_bggr8`, 1 thread | raw, 4 threads | MB / frame | BGR, 1 thread | BGR, 4 threads | MB / frame |
|---|---|---|---|---|---|---|
| 1920×1200 | 45.6 fps | 161.7 fps | 2.1 | 14.4 fps | 53.7 fps | 3.6 |
| 2448×2048 | 20.0 fps | 75.9 fps | 4.6 | 6.9 fps | 26.3 fps | 7.2 |

About 3× the frame rate of BGR. On disk it is 1.6–1.7× smaller, not 3×: PNG compresses a mosaic poorly, because
neighbouring pixels belong to different colours (bytes before compression are a third). At 5 MP and 20 Hz that is
≈ 92 MB/s instead of ≈ 144 MB/s. Converting on the grab thread, which BGR also needed, is not in these figures.

**Known answer** (`tests/e2e/test_raw_bayer.py`; rendered checkerboard, true fx = fy = 500, c = (320, 240), unbalanced
channel responses, noise 0.6 % of full scale; replay → record → check → import → calibrate): stored files
byte-identical to the source;

| Recorded as | fx | fy | cx | cy | RMS |
|---|---|---|---|---|---|
| mono8 (luma of a three-sensor camera) | 500.18 | 500.28 | 320.07 | 240.58 | 0.162 px |
| `bayer_bggr8`, converted when read | 501.05 | 501.17 | 320.03 | 240.34 | 0.184 px |
| the same mosaic converted to BGR at capture | 501.04 | 501.16 | 320.03 | 240.36 | 0.184 px |
| `bayer_rggb12`, converted when read | 500.22 | 500.30 | 319.85 | 240.08 | 0.183 px |

Over 12 noise seeds (8-bit BGGR): converting when read and at capture differ by at most 0.03 px in any parameter, so
deferring the conversion costs nothing. Both differ from mono by 0.82 ± 0.04 px in fx and fy (0.16 %), a systematic
cost of demosaicing these renders, whose edges are one pixel wide (no lens blur); not measured on a real colour
camera. Keeping the raw data means a better conversion can be applied later without recording again.

## Endurance: is what was sent what is on the disk? (2026-12-17, development PC, simulated sensors)

`tests/unit/test_recording_endurance.cpp`: a camera and an IMU that number every sample deliver in real time, then everything in
the files is compared with what was sent: pixels bit for bit, size, format, IMU values to the last digit, the host and the
device time of every sample, and the counts of `capture.json`. Three planted errors (one exchanged picture, one IMU value
changed in its last digit, one time changed by 1 ns) were each found. The ordinary suite runs it for 2 s; longer by
environment variables (in the file).

| Run | Sent | Written | Compared | Memory |
|---|---|---|---|---|
| 10 min, 1920×1200 `bayer_bggr8` at 20 Hz and IMU at 200 Hz | 12 000 pictures, 120 000 samples | all | all equal | 73 MiB after 1 min and at the end |
| 100 min, IMU alone at 200 Hz, PC very busy (load up to 67: compilers, containers) | 1 200 000 samples | **2329 fewer**, all counted as dropped | the rest equal | 68 MiB after 10 min and at the end |
| The same after the fix below, PC busy part of the time | 1 200 000 samples | all | all equal | 68 MiB after 10 min, at most, and at the end |
| 30 min after the fix, pictures and IMU as in the first row, PC busy part of the time | 36 000 pictures, 360 000 samples | all | all equal | 79 MiB after 3 min, at most 178, 80 at the end |
| 30 min through `engine::record` with the loop of `vnext/simple-collect` (`275a8bb`), beside a full local CI for part of the time | 36 000 pictures, 360 000 samples | all | all equal | 75 MiB after 3 min, at most 356, 262 at the end (below) |
| The same 30 min again with the corrected memory limit (`8739461` and `487765a`) | 36 000 pictures, 360 000 samples | all | all equal | 79 MiB after 3 min, at most 336, 82 at the end; in use 22, at most 270, 22 |

The first four drove the recorder itself. Since `abebc4f` the test goes through `engine::record`, the loop of every recording.
All of it on a fast desktop. It says nothing about a Jetson, a real driver or the transport to mscal.

**The 2329 lost samples are a defect, fixed the same day.** The rows are synced to the disk on the thread that writes them,
and only 256 samples could wait meanwhile, pictures and IMU together: 1.3 s of an IMU at 200 Hz, 1.2 s with a camera. Now
65 536 may wait (about 10 MB), and IMU samples are no longer refused because waiting pictures fill their 512 MiB.
`Devices.ADiskThatStandsStillCostsNoImuSamples` holds the disk still for 6000 samples: before, 5772 were lost; now none, and
pictures are still refused once their memory is used up. In the long run itself the cause is an
inference: its log did not say which of the three drop counters it was (it does now).

Recordings from the same day show it directly. Three replays of EuRoC `imu_april` recorded in parallel by three programs
(`mscal collect`, before the fix) lost 4 + 28, 7 + 85 and 10 + 107 pictures + IMU samples, every one counted as
`dropped_queue`. The longest gap of all three falls on the same tenth of a second of the clock, though they began 1.2 s
apart: something outside held the disk up. In the 30-minute run the memory rose by about 100 MiB
for a while, which is about 43 pictures or 2 s waiting for the disk, and nothing was lost; 256 samples would have been full after
1.2 s. That is inferred from the memory, not seen at the disk. **Not shown yet:** a stall observed directly that the new queue survived. Two attempts to bring one
about (150 s beside three programs syncing 2 GB each; the three parallel replays again) lost nothing with either version.

**The run on `275a8bb` was reported as failed by the test, for its memory, not its data.** Around the 17th minute about 280 MiB of pictures waited (about 6 s;
256 samples would have been full after 1.2 s), and resident memory then stayed at 262 MiB for the last 12 minutes; the
test allowed 64 MiB of growth. Reproduced with the disk held for 6 s three times: what the program uses went back to
16 MiB each time, and resident memory to the same 259 MiB, because the allocator keeps freed memory and uses it again for the next stall.
So it is not a leak. The test now limits the memory in use, by the same 64 MiB, and resident memory by what may wait (512 MiB)
and 64. Checked: a held disk passes, a planted leak of 1 MiB a second fails. For the Jetson: mscal may hold up to
about 600 MiB after a stall, until the recording ends.

### Pictures lost before mscal, over ROS 2 topics (same day, local fake driver, no sensor)

The listener of `vnext/simple-collect` is not part of this branch yet; measured for its integration. Python publisher, 30 s per
case, 20 Hz, `rmw_fastrtps_cpp`, localhost, this PC's default socket buffers (208 KiB):

| Driver offers | Listener asks for | Size | Lost |
|---|---|---|---|
| best effort | best effort, queue 5 / 50 | 1920×1200 | 15 / 38 of 600 |
| reliable | best effort, queue 5 | 1920×1200 | 11 of 600 |
| reliable | **reliable**, queue 5 / 10 | 1920×1200 | **0 of 600 / 0 of 601** |
| best effort | best effort, queue 5 | 640×480 | 0 of 601 |

With the listener frozen for 12 s, the driver kept 20.0 pictures/s and a second listener lost nothing, whichever of the two the
frozen one had asked for (one run each). The bags recorded on the rig (2026-12-11, 2026-12-16) say that its drivers offer reliable. Not
tested with the rig's driver or on the Jetson.

## Durability (design; the power-loss part is untested)

- Process crash (SIGKILL, tested): at most one flush interval of rows is lost (measured 0.17–0.22 s for 0.25 s).
- Power loss (not testable here): at every flush the CSV files are `fdatasync`'ed and the manifest is written
  atomically with `fsync` of the file and its directory, so rows up to the last flush should be on the disk;
  image files are not synced (a cut or missing image drops its row in `recover`). Not verified on real hardware.
- A recording in progress holds an exclusive `flock` on `mav0/` (released by the kernel when the process ends,
  also on SIGKILL): `check` reports it as in progress, `recover` and import refuse it (tested while the child
  records).
