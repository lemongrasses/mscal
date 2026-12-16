# Release-candidate checklist (Jetson)

What must be true before mscal goes onto the rig's Jetson Orin NX, in order. Prepared offline on 2026-12-15:
**nothing here has been run on the device**. Part A needs no device. Parts B to D are the owner's, or need the owner's
authorisation at that point; hardware stays disabled until part D.

Each line records who did it, when, and the output. An emulated run (`scripts/package_check.sh`) shows that the
programs work, never how fast they are.

## Owner decisions before a candidate is cut

| # | Decision | Default until decided |
|---|---|---|
| 1 | Version of the candidate (the package is 0.1.0 today). Debian sorts `0.2.0~rc1` before `0.2.0`, so an upgrade from candidate to release works | no candidate is tagged |
| 2 | Branch or tag it is cut from (`main` is not touched) | `vnext/main` |
| 3 | Is LiDAR calibration part of it? Its results are candidates only (KI-2, KI-3, KI-4) | included, labelled candidate |
| 4 | Camera resolution, rate and pixel format the rig must record (`docs/timing.md` item 1) | unknown; B4 is read against 2448×2048 at 20 fps |
| 5 | Free space to keep, and the longest recording | 1 GiB (`--min-free-mb`), length open |

## A. Offline, on the development PC

| # | Check | Command | Pass |
|---|---|---|---|
| A1 | Clean tree at the candidate commit | `git status --short` | no tracked change |
| A2 | All tests, x86 and emulated ARM64 | `scripts/ci_local.sh` | `build/ci-local/summary.txt` all passed, for this commit |
| A3 | Package built, installed and smoke-tested | `scripts/package_check.sh` | summary ok, for this commit |
| A4 | No hardware adapter, policy or data in the package | `dpkg -c build/package-arm64/*.deb` | only the paths of `docs/deployment.md` |
| A5 | Known issues reviewed, limits in the release note | `docs/known-issues.md` | every open issue named |
| A6 | Checksum kept with the package | `sha256sum build/package-arm64/*.deb` | recorded here |
| A7 | A changed sealed record is refused | `ctest -R 'e2e_tampered_records\|test_store'` | passed; acceptance validation, adoption and a formal export each refuse a record that no longer matches its content hash (KI-8) |
| A8 | An unreadable record is named, not dropped | `ctest -R 'e2e_tampered_records\|test_store'` | passed; `history`, `status`, `workflow` and the GUI's history page each name a record they could not read, and say when it was written by a newer mscal (KI-9) |
| A9 | Malformed input is refused, never fatal | `ctest -R 'number_parsing\|test_core\|test_data'` | passed; no throwing number conversion in `src/` or `apps/`, and the three inputs that aborted mscal are each refused with a message (KI-10) |

## B. On the device, no sensor involved (owner)

mscal is a normal package: no service, no boot-time part, no udev rule. Stop if any line differs.

| # | Check | Command | Pass |
|---|---|---|---|
| B1 | State before: system, power mode, space | `cat /etc/nv_tegra_release; nvpmodel -q; df -h; dpkg -l \| grep -E 'opencv\|yaml-cpp\|qtbase5'` | recorded; L4T 36.x, OpenCV 4.8 |
| B2 | Dry run of the installation | `apt-get install -s ./mscal_*_arm64.deb` | installs `mscal` only; **removes and upgrades nothing** |
| B3 | Install; gates closed | `sudo apt install ./mscal_*_arm64.deb`, then `mscal --version && mscal devices` | the version; gates closed; no `~/.config/mscal/hardware.json` |
| B4 | Recording throughput (below), with the rig's own software running and again without it | `mscal-bench-recording --out <new folder on the recording disk> --json bench.json --minutes 15 --note "<power mode, fan>"` | exit 0: every frame written, for the rate of decision 4 |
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
| C3 | A package **with** the pylon adapter built, and the policy file reviewed (`docs/devices.md`) | explicit authorisation, naming the device |

## D. First session with sensors (owner present)

| # | Check | Pass |
|---|---|---|
| D1 | The camera's settings read and kept; nothing written to it | snapshot in `capture.json`, including `PixelFormat`, `ReverseX/Y`, `OffsetX/Y` and binning / decimation (they change which colour a pixel carries while `PixelFormat` is unchanged), and `failed_grabs` |
| D2 | 60 s recording, then `mscal record check` | complete, nothing dropped; `failed_grabs` in `capture.json` is 0 (a frame the adapter cannot copy is counted there and nowhere else: see below) |
| D3 | Colours of one frame in a review window (pattern, `ReverseX/Y`); MB per frame against B4 | red is red; margins still hold |
| D4a | For a 10 / 12-bit format: the camera's bit depth against the recorded `pixel_format`, and the largest stored value | the depth is the camera's, not a guess (a wrong depth makes every image 4x or 16x too dark) |
| D4 | `mscal dataset timing` | device clocks and jitter reviewed; no synchronisation assumed |
| D5 | The settings equal the snapshot afterwards; the rig's own software runs as before | unchanged |

## Going back

`sudo apt remove mscal` removes the package; recordings and workspaces stay. mscal changes no system setting, so nothing
else has to be undone. Workspaces written by a newer version may not open in an older one: keep a copy of a workspace
before an upgrade.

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
  and only counted in `failed_grabs`; a frame whose format differs from the stream's is loud (the recording
  fails, `tests/unit/test_devices.cpp`). Read `failed_grabs` at D2 rather than relying on a message.

## Not decided or not known yet

- Speed, heat and disk of the Jetson: B4 is the first measurement.
- Behaviour on power loss: designed for, never tested (`docs/evidence/recording_reliability.md`).
- Signing, or a package repository: the `.deb` is copied by hand, with its checksum.
- A malformed *row* in an IMU CSV (too few columns, or a value that is not a number) is skipped by the
  reader without being counted, so a file half of whose rows are unusable reads as a shorter recording.
  Backward and duplicate stamps are refused loudly (`imu_noise` and `camera_imu` both stop on
  `non_increasing`), and a dropped row leaves a 2x interval, which is below the 3x gap threshold, so
  nothing names it. Counting dropped rows and reporting them in the timing report is the fix; not done.
- A content hash catches a record that was changed, not one that was deliberately re-sealed (KI-8).
