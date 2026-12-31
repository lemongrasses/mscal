# Release-candidate checklist (Jetson)

What must be true before mscal goes onto the rig's Jetson Orin NX, in order. Prepared offline on 2026-12-15:
**nothing here has been run on the device**. Part A needs no device. Parts B to D are the owner's, or need the owner's
authorisation at that point; hardware stays disabled until part D.

Each line records who did it, when, and the output. An emulated run (`scripts/package_check.sh`) shows that the
programs work, never how fast they are.

## Owner decisions before a candidate is cut

| # | Decision | State |
|---|---|---|
| 1 | Version of the candidate (with the commit behind a `+`; `CMakeLists.txt`). Debian sorts `0.2.0~rc1` before `0.2.0`, so an upgrade from candidate to release works | **0.2.0~rc1**, once the required checks pass (2026-12-17). Cut on 2026-12-24: [release-notes.md](release-notes.md) |
| 2 | What it contains, and the branch it is cut from (`main`, since 2026-12-18) | the **simple workflow** of `vnext/simple-collect`, integrated first: the candidate shows the intended way of working, not the present GUI because it passes CI (2026-12-17). Cut from `vnext/main` after the integration |
| 3 | Is LiDAR calibration part of it? Its results are candidates only (KI-2, KI-3, KI-4) | included, candidate only (2026-12-17) |
| 4 | Camera resolution, rate and pixel format the rig must record (`docs/timing.md` item 1) | the sensor's own, unchanged, with its timestamps (2026-12-17). The rig's recording of 2026-12-16 was 1920×1200 `bayer_bggr8` at 20 Hz; B4 is read against 2448×2048 at 20 fps until the camera is confirmed |
| 5 | Free space to keep, and the longest recording | 1 GiB (`--min-free-mb`), length open |
| 6 | Which pictures of the camera step are kept | **all of them**; only the selected ones are used for the calibration, the status of the selection is kept, and the selection can be reviewed or changed later (2026-12-17) |
| 7 | IMU data with gaps | a calibration fails when more than half of the motion is affected. Less than half is not enough by itself: the remaining motion and the continuity of its timing must meet the requirements too (2026-12-17). What guards this, and what does not yet: `docs/evidence/imu_loss.md` |

## A. Offline, on the development PC

| # | Check | Command | Pass |
|---|---|---|---|
| A1 | Clean tree at the candidate commit | `git status --short` | no tracked change |
| A2 | All tests, x86 and emulated ARM64 | `scripts/ci_local.sh` | `build/ci-local/summary.txt` says "passed, everything a push needs", for this commit |
| A3 | Package built from the tested programs, installed and smoke-tested | part of A2 (alone: `scripts/package_check.sh`) | `build/package-arm64/summary.txt` ok, for this commit |
| A4 | No native hardware adapter, policy or data in the package (the ROS 2 listener is in it, behind the closed gate) | `dpkg -c build/package-arm64/*.deb` | only the paths of `docs/deployment.md` |
| A5 | Known issues reviewed, limits in the release note | `docs/known-issues.md`, [release-notes.md](release-notes.md) | every open issue named |
| A6 | Checksum kept with the package | `sha256sum build/package-arm64/*.deb` | recorded here |
| A7 | A changed sealed record is refused | `ctest -R 'e2e_tampered_records\|StoreTest'` | passed; acceptance validation, adoption and a formal export each refuse a record that no longer matches its content hash (KI-8) |
| A8 | An unreadable record is named, not dropped | `ctest -R 'e2e_tampered_records\|StoreTest'` | passed; `history`, `status`, `workflow` and the GUI's history page each name a record they could not read, and say when it was written by a newer mscal (KI-9) |
| A9 | Malformed input is refused, never fatal | `ctest -R 'number_parsing\|^Parse\|^ImageFolder\|^TumViNpy\|^ImuRows'` | passed; no throwing number conversion in `src/` or `apps/`, and the three inputs that aborted mscal are each handled with a message (KI-10); missing IMU samples are counted, named and judged (KI-11) |

## B. On the device, no sensor involved (owner)

mscal is a normal package: no service, no boot-time part, no udev rule. Stop if any line differs.

| # | Check | Command | Pass |
|---|---|---|---|
| B1 | State before: system, power mode, space | `cat /etc/nv_tegra_release; nvpmodel -q; df -h; dpkg -l \| grep -E 'opencv\|yaml-cpp\|qtbase5'` | recorded; L4T 36.x, OpenCV 4.8 |
| B2 | Dry run of the installation | `apt-get install -s ./mscal_*_arm64.deb` | installs or upgrades `mscal` only; **removes nothing, upgrades nothing else** |
| B3 | Install; gates closed | `sudo apt install ./mscal_*_arm64.deb`, then `mscal --version && mscal devices` | the version; gates closed; no `~/.config/mscal/hardware.json` |
| B4 | Recording throughput (below), with the rig's own software running and again without it | `mscal-bench-recording --out <new folder on the recording disk> --json bench.json --minutes 15 --note "<power mode, fan>"` | exit 0: every frame written, for the rate of decision 4 |
| B4b | Time of the search after Stop in the camera step, which looks at up to about 600 pictures and the ones beside them (more in a recording over 5 min) | a copied recording of the rig: `time mscal collect camera --replay <recording> ...` (`vnext/simple-collect`), in a workspace for this test | recorded; guessed 2 to 3 min from half-size figures. How long is acceptable is the owner's decision |
| B4c | Time of a trial fit while collecting (KI-16), the whole of it, with the fast way and without | the same pictures as on the PC (EuRoC `cam_april`, 55), nothing else running, when the owner allows it | recorded, and beside it the pictures searched and the pictures taken. Not measured on the Jetson so far; its OpenCV is NVIDIA's 4.8.0, whose own changes nobody has read |
| B4d | The type on the rig's own screen, next version: how high the page's type is, and whether the drawing of where the sensors are stands with a camera + IMU result in use | `mscal-gui`, step 2; a screenshot at the window's full size, and `xdpyinfo \| grep -E 'dimensions\|resolution'` | recorded: the screen's size, the height of a line of the page's text in pixels, drawing or not. At 1280×640 it stands with type up to 17 px high (Ubuntu, 11 pt at 96 dpi), and larger type needs a higher window. If the page says "The drawing needs a higher window.", report it: it is a finding, not a fault to hide |
| B5 | Simulated recording through the whole path | `mscal record --mock --mock-pixel-format bayer_bggr8 --duration 20 --realtime --out <dir>`, then `mscal record check <dir>` | nothing dropped; consistent |
| B6 | GUI starts on the device's display | `mscal-gui` | the window opens; a workspace can be created |
| B7 | Nothing left behind when it is removed | `sudo apt remove mscal` | B1 output unchanged; then install again |

### Reading the benchmark (B4)

`mscal-bench-recording` pushes generated frames through the recorder the rig will use. It reaches no camera, workspace
or policy file, writes only into the new folder and removes it. With the defaults it needs about 5 GB free: during the
long run files are deleted once they are on the disk.

| Line | Answers | Against |
|---|---|---|
| `peak` | how fast frames can be encoded, per size, format and thread count | camera rate × 1.5 |
| `disk` | sequential write speed, `fdatasync` included | MB per frame × rate × 2 |
| `sustained` | whether the rate holds while everything is hot: frames dropped, frames not yet on the disk ("behind"), hottest zone, slowest core | `KEPT UP`; "behind" stays level (the disk is synced every 2 s, so it and the rate swing by a few seconds of frames), clocks do not fall |

The 1.5 and 2 are planning margins, not measurements. Real images compress differently from the generated scene, so the
first real recording is checked again (D3). Figures of the development PC for comparison:
`docs/evidence/recording_reliability.md`. If it does not keep up, in this order: raw Bayer rather than BGR (already the
default), more encoder threads, a lower rate or region in the camera, another disk. Never: ignore the drops.

## C. Before any sensor is opened (owner decides)

| # | Check | Pass |
|---|---|---|
| C1 | The open questions of `docs/timing.md` answered on the device (clock of each stamp, trigger, exposure) | answers recorded there |
| C2 | Who else uses the camera and the IMU, and how that software is stopped and started again | written down |
| C3 | A package or folder **with** the pylon adapter built, and both policy files reviewed (`docs/devices.md`) | explicit authorisation, naming the device |

## D. First session with sensors (owner present)

| # | Check | Pass |
|---|---|---|
| D1 | The camera's settings read and kept; nothing written to it | snapshot in `capture.json`, including `PixelFormat`, `ReverseX/Y`, `OffsetX/Y` and binning / decimation (they change which colour a pixel carries, on some models while `PixelFormat` is unchanged) |
| D2 | 60 s recording, then `mscal record check` | complete, nothing dropped; in `device_report` of `capture.json` `failed` and `not_copied` are 0 and `settings_changed` holds nothing unexpected |
| D3 | Colours of one frame in a review window (pattern, `ReverseX/Y`); MB per frame against B4 | red is red; margins still hold |
| D4a | For a 10 / 12-bit format: the camera's bit depth against the recorded `pixel_format`, and the largest stored value | the depth is the camera's, not a guess (a wrong depth makes every image 4x or 16x too dark) |
| D4 | `mscal dataset timing` | device clocks and jitter reviewed; no synchronisation assumed |
| D4b | Recording from the running ROS 2 drivers (with the simple page, ADR-0008): `ros2 topic info -v` on both topics before, the drivers' rate before and while mscal listens | the rate does not change. With a driver that keeps an unlimited history, a reliable listener that stalls can hold single publish calls up (170 ms at most, a fake driver, 2026-12-17; none with a limited history); the bags do not say which the rig's drivers use |
| D5 | The settings equal the snapshot afterwards; the rig's own software runs as before | unchanged |

## E. Sustained recordings (after D, owner present, same authorisation)

They answer whether the rig's data reaches the disk whole: the sensor's own resolution, rate, pixel format and times, over
minutes for the camera and hours for the IMU. Nothing is written to a sensor. Prepared offline on 2026-12-17; **not run on the
device**. The same comparison without a sensor is `test_recording_endurance` (`docs/evidence/recording_reliability.md`).

Before each: note the power mode, the free space and what else runs; the rig's own software runs as in normal use.

| # | Recording | Needs | Pass |
|---|---|---|---|
| E1 | Camera + IMU, 10 min, rig at rest, board not needed | B4 passed; about 1.9 GB per minute (the rig's own pictures take 1.5 to 1.7 MB each as lossless PNG, at 1920×1200 and 20 Hz) | all of the list below |
| E2 | The same for 30 min, with the case closed as in use | E1 passed | as E1; the second half loses no more than the first |
| E3 | IMU alone, at rest, 2 h (the shortest the noise calibration accepts); if it passes, 6 h or overnight | a firm base, nobody near | as E1 for the IMU. It tests the **recording**; whether it can also give the noise calibration is decided first, by the line below |

**Before E3, look at the IMU's own times.** Receive times are not good enough for the noise calibration: on 2026-12-16 they came in
bursts (`rate_jitter` 3.6, at most 0.2 is accepted), and the IMU's own times stood still. If they stand still again, no
recording, however long, can pass `imu_noise` on this rig; do not spend a night on it. It needs the IMU's times to run (satellite
time, or a counter in its packets): `docs/timing.md`, question 4.

What to check after each, from `capture.json`, `mscal record check` and `mscal dataset timing`:

1. **Whole:** state `complete`; received = written; every drop count 0; `failed_grabs` (native adapter) or `lost_transport` (ROS 2
   topics) 0, and `missing_by_stamps` 0. A loss before mscal is the driver's, the middleware's or the network's, and is named as such.
2. **Rate:** samples ÷ duration within 0.5 % of the rate the driver states. The share missing and the longest interval are noted.
3. **Unchanged:** width, height and `pixel_format` equal the driver's own (D1). One picture opened and looked at.
4. **Times:** receive times increase; the device's times, when they run, increase and keep a steady rate against the
   receive times. On 2026-12-16 the IMU's own times stood still (no satellite time): then there is nothing to compare, and it is said.
5. **The computer:** memory of mscal at the start and the end; hottest zone; the rig's own software kept its rate.

If pictures are lost before mscal (`lost_transport`, `missing_by_stamps`), record the same minute with the rig's own recorder and compare. If both
lose, it is the transport; what to change there (socket buffers, shared memory, the driver's QoS) is the owner's decision, since it
changes the rig's system.

## Going back

`sudo apt remove mscal` removes the package; recordings and workspaces stay. mscal changes no system setting, so nothing
else has to be undone. Workspaces written by a newer version may not open in an older one: keep a copy of a workspace
before an upgrade. What going back costs with a checkerboard of two square sizes: [deployment.md](deployment.md).

## What the offline review of the raw Bayer and 10 / 12-bit path left to the device (2026-12-16)

Reviewed end to end offline: pixel-format names, the ROS-to-OpenCV pattern mapping, 10 / 12-bit unpacking
(PFNC `p` and GigE Vision `Packed`), the recorder's checks, metadata through `capture.json` and `sensor.yaml`,
conversion on read, and the corners a calibration then finds. Evidence: `tests/unit/test_pixel_format.cpp`
(every pattern x 8 / 10 / 12 / 16 bit against a mosaic built from the pattern letters, and packed byte layouts
written out by hand), `tests/e2e/test_raw_bayer.py` (whole chain, intrinsics against a known answer),
`tests/e2e/test_convert_rosbag2.py` (the four patterns, and 16-bit containers), `tests/image_reads.py`.
Nothing in that path can be checked further without a camera; what remains for the device:

- **Effective pattern.** `ReverseX/Y`, odd `OffsetX/Y` and binning change which colour a pixel carries while
  `PixelFormat` still names the same pattern. mscal records those settings (D1) but cannot know the rule the
  camera applies: D3 decides it on a real frame.
- **Bit depth.** The adapter records what `PixelFormat` names (`Mono12p` -> `mono12`). D4a confirms it against
  the camera's own setting.
- **A frame the adapter cannot copy** (a packed row with padding, a buffer shorter than the image) is skipped
  and counted in `device_report.not_copied` (until 2026-12-25 it was to be in `failed_grabs`, which was always 0); a frame whose format differs from the stream's is loud (the recording
  fails, `tests/unit/test_devices.cpp`). Read `device_report` at D2 rather than relying on a message.

## What the system-level quality review of 2026-12-16 covered (offline, no hardware)

Reviewed by reading the code and by probing the real CLI on workspaces built for the purpose. The
oracle was not "does the command survive": it was whether damaged or impossible input is ever
presented as valid, and whether anything the program drops is named.

| Area | Result |
|---|---|
| Workspace integrity | Two defects found and fixed: a changed sealed record read as valid (KI-8), an unreadable record vanished from every list (KI-9). Their limits are listed below. |
| Malformed input | One defect found and fixed, a class rather than a case: a number too large in the input aborted the process (KI-10); a guard in the suite rejects new uses of the conversions that caused it. |
| Timestamps | Backward and duplicate stamps are counted by the reader (`non_increasing`) and **refused** by the algorithms that need a uniform time base: `imu_noise` stops ("Allan variance needs a uniform time base"), `camera_imu` stops ("IMU stream too short or timestamps not increasing"). `mscal dataset timing` reports count, rate, jitter, non-increasing stamps and gaps per stream, and names a stream with no timestamps at all. One defect found and fixed: unusable IMU rows were dropped silently and changed the noise result; acceptance now judges what is missing (KI-11, `docs/evidence/imu_loss.md`). |
| Coordinate frames | `scripts/convert/rosbag_params.py` refuses empty or identical frame names, values that are not finite, a quaternion that is not a rotation, a frame with two parents, an edge stated twice with different values, and a loop; `ros_tf_static` refuses an unknown frame (listing the ones in the file), two frames that are not connected, both sensors in one frame, and a loop, and records the chain it composed and that a static transform states no time offset. Most of these have a test in `e2e_rosbag_params`; empty or identical names, and a loop met by `ros_tf_static`, were only read in the code. A parent and child swapped in the bag cannot be detected. Gap: the frame chosen in the selector is not compared with the `frame_id` the images carry — the parameter set says so in `frames` ("not checked"). |
| Recording interruption | Unsealed runs are sealed as Aborted on reopen and reported; a torn last line of `events.jsonl` is quarantined and reported; `mscal record check` counts truncated rows. Tests: `StoreTest.UnsealedRunIsAbortedOnReopen`, `e2e_record_recover`. Untested: real power loss (below). |
| Backward compatibility | `mscal.run.v1` and `mscal.task.v1` are read and upgraded in memory; 647 of the 755 runs and 6 of the tasks on the development PC are those versions; all 5099 records carry a schema this build accepts. A newer schema is now named as such instead of looking like damage (KI-9). |
| GUI / CLI consistency | One engine call decides the words: `describe_slot`, `outcome_text`, `model::status_text`. `Consistency.SameStateInPlanCliWorkflowAndExport` pins the plan, `mscal status`, `mscal workflow --json` and the export to the same label, and the new "Not valid — a sealed record has been changed" goes through the same call. The GUI history page now shows the unreadable-record sentence the CLI prints. |
| Hardware access | With a temporary `HOME` and `XDG_CONFIG_HOME`, `mscal devices` reports "hardware: disabled (closed: .../hardware.json does not exist (only the owner creates it))", exit 0, and creates no file anywhere under that home. No device was enumerated or opened at any point in this review. |
| Packaging | A3 above; run against the candidate commit. |

## Not decided or not known yet

- Speed, heat and disk of the Jetson: B4 is the first measurement.
- Behaviour on power loss: designed for, never tested (`docs/evidence/recording_reliability.md`).
- Signing, or a package repository: the `.deb` is copied by hand, with its checksum.
- How far an IMU may have gaps on this rig: the limit of `imu_support` rests on one marginal case in public data (KI-11), and whether
  `lever_arm_support` should decide is open (KI-12).
- A content hash catches a record that was changed, not one that was deliberately re-sealed (KI-8).
