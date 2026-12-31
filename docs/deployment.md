# Deployment

How mscal is installed on a computer that records and calibrates (the Jetson Orin NX of the rig, or an Ubuntu
22.04 PC). Status 2026-12-16: installed on the rig's Jetson (the package built from `0417c30`, after one from `98e4443`
the same day); only the package `mscal` was added, the GUI opens on its display, the hardware gate is closed.

## The package

`mscal_<version>_<arch>.deb` (CPack, `cmake/Packaging.cmake`). The version is the project's with the commit the programs were built
from: `0.2.0~rc1+20261224.0100.1234567` is the first candidate of 0.2.0, commit 1234567, made on 2026-12-24 at 01:00 UTC (the commit's time, not the
build's; commit and time are an example), with `.modified` behind it when the source was not that commit exactly. A build from a source archive has the plain
version. A package of a later commit counts as newer, every `0.2.0~rc1` as newer than every `0.1.0`, and `0.2.0` as newer than its candidates. Packages up to
4922a9b, also the one on the Jetson since 2026-12-23, are a plain `0.1.0`. What is new, what is open and what was not checked: [release-notes.md](release-notes.md).

Contents:

| Path | What |
|---|---|
| `/usr/bin/mscal` | the CLI |
| `/usr/bin/mscal-gui` | the GUI (builds with `MSCAL_BUILD_GUI`, as the `release` preset) |
| `/usr/bin/mscal-bench-recording` | recording throughput of the computer with generated frames; no camera, no hardware code (`docs/release-candidate.md`) |
| `/usr/share/mscal/convert/*.py` | the offline converters for rig recordings (python3; `rosbags` as in `docs/guide/rig-recording.md`) |
| `/usr/share/mscal/ros2/mscal_ros2_stream.py` | the ROS 2 listener (builds with `MSCAL_WITH_ROS2`, as the ARM64 package) |
| `/usr/share/applications/mscal.desktop` | the menu entry of the GUI |
| `/usr/share/doc/mscal/` | README, LICENSE, the user guide, deployment, release notes, release-candidate checklist, devices, timing, interchange, known issues |

mscal's own libraries and the fetched ones (apriltag, Ceres, CLI11, nlohmann_json) are linked statically;
`Depends` lists the system libraries (OpenCV, yaml-cpp, Qt 5, the C++ runtime). On the Jetson the OpenCV package
is NVIDIA's `libopencv` 4.8.0, which ships no shlibs file, so it is declared explicitly
(`-DMSCAL_DEB_EXTRA_DEPENDS='libopencv (>= 4.8.0)'`); on Ubuntu `dpkg-shlibdeps` finds Ubuntu's OpenCV packages.

Hardware: the ARM64 package contains the ROS 2 listener (read-only, `docs/devices.md`), **no native adapter**
(`MSCAL_WITH_PYLON` is off) and **no hardware policy**. Installed, `mscal devices` reports the gates closed and nothing
is listened to, enumerated or opened. The owner opens the gate once per machine, as the GUI also shows:

```
mkdir -p ~/.config/mscal && echo '{"schema": "mscal.hardware_policy/1", "hardware_enabled": true}' > ~/.config/mscal/hardware.json
```

## Building it

| Target | Command | Where the result goes |
|---|---|---|
| ARM64 (Jetson), from this PC | `scripts/package_check.sh` (snapshot of HEAD; `--worktree` for the working tree) | `build/package-arm64/` (`.deb`, `summary.txt`, logs) |
| This machine (amd64) | `cmake --preset release -DMSCAL_BUILD_TESTS=OFF && cmake --build build/release && cd build/release && cpack -G DEB` | `build/release/` |
| On the Jetson itself | as amd64, on the Jetson (`dpkg-shlibdeps` then names the Jetson's packages; add the OpenCV dependency as above) | |

amd64 as checked 2026-12-11: `cpack -G DEB` in the `headless` build tree gave `mscal_0.1.0_amd64.deb` with Ubuntu's
OpenCV 4.5 packages in `Depends` (found by `dpkg-shlibdeps`) and only the files above; it was not installed. The
`release` command line in the table was not run as such.

`scripts/package_check.sh` cross-compiles the `package` preset (Release, GUI and ROS 2 listener on) against the Jetson-like
image's libraries, in the build tree in which `scripts/ci_local.sh` tests that preset (the tests are not packaged), packages it inside the Jetson-like ARM64 image (so the dependencies are the Jetson's), then
installs it in a fresh Jetson-like container **without network** (every dependency must already be there, as
on the Jetson) and smoke-tests it.

## Smoke test (what `package_check.sh` runs after installing)

`--version` of the three programs (version and commit, as `mscal 0.2.0~rc1 (1234567)`); `mscal devices` (gates closed, no policy file created); a simulated recording
(`mscal record --mock`), `record check`, import, `dataset timing` (device clocks); a DSO `camera.txt` imported as
external intrinsics; every library of `mscal` and `mscal-gui` resolved (`ldd`), `mscal` on NVIDIA's OpenCV
4.8 (`libopencv_core.so.408`); a converter's `--help`; `apt-get remove` leaves nothing in `/usr/bin`.

Result 2026-12-11 (`scripts/package_check.sh` on the committed HEAD `7939cca`): build ok, `mscal_0.1.0_arm64.deb`
(7.0 MB), install + smoke ok (emulated ARM64). `Depends: libopencv (>= 4.8.0), libc6 (>= 2.35), libgcc-s1 (>= 3.0), libqt5core5a (>= 5.14.1),
libqt5gui5 (>= 5.11.0~rc1) | libqt5gui5-gles (>= 5.11.0~rc1), libqt5widgets5 (>= 5.14.1), libstdc++6 (>= 12),
libyaml-cpp0.7 (>= 0.7.0)`.

## Installing (the owner, on the device)

```
sudo apt install ./mscal_0.2.0~rc1+20261224.0100.1234567_arm64.deb   # the name of your file; dependencies from the Jetson's own repositories
mscal --version && mscal devices             # gates closed until the owner enables hardware
sudo apt remove mscal                        # workspaces and recordings are the user's files: not removed
```

A newer package is installed with the same command, also over a plain `0.1.0`; apt lists `mscal` as upgraded. The same package
once more needs `sudo apt install --reinstall ./<file>`: without it apt says "already the newest version" and changes nothing.

Back to an older package, also to a plain `0.1.0`: the same command with the older file. Tell the file by its sha256, not by its name:
builds up to 4922a9b all had the name `mscal_0.1.0_arm64.deb`. The sum of the 0.1.0 release is in [release-notes.md](release-notes.md).

```
sha256sum <older file>.deb              # compare first
sudo apt install ./<older file>.deb
```

apt says "The following packages will be DOWNGRADED: mscal" and asks "Do you want to continue? [Y/n]"; answer `y`. With `-y` it stops
with "Packages were downgraded and -y was used without --allow-downgrades"; then add `--allow-downgrades`.
(Tried 2026-12-23 with empty test packages in the Jetson-like image, not on the device.) What 0.1.0 does with the records of 0.2.0~rc1: [release-notes.md](release-notes.md).

**With a checkerboard of two square sizes in use** (`colSpacingMeters` and `rowSpacingMeters`, new after 0.2.0~rc1), going back to 0.2.0~rc1 or
older costs this. Tried 2026-12-31 with the command line of 2b8044b (it stores and reads records as 0.2.0~rc1 does) on a scratch workspace; its GUI was only read:

- Tasks and results with that board are refused with "written by a newer mscal". They stay as they are. Adopt the older step 1 result again; `mscal workflow` offers it.
- The page asks for the board and does not say why. It starts with 6 x 9 corners and 30 mm, and **OK stores these**, also when only a topic was changed. Type the real board.
- A calculation with that board that was cut off is closed for good without its settings and without the name of its task. The task itself stays.

Back on the newer version the rest is there again, and the page asks once which of the two boards is on the rig.

`mscal --version`, `mscal-gui --version` and `mscal-bench-recording --version` name the commit they were built from, and say
"modified" when the source was not that commit exactly; Help > About in the GUI shows the same line. A build from a source
archive says "unknown commit". Packages up to 4922a9b print the version only.

Workspaces, recordings and `~/.config/mscal/` are never part of the package and are left alone by removal.

The order of checks from the development PC to the first session with sensors is in `docs/release-candidate.md`.

## Not covered yet (open)

- No recording from the live sensors through mscal on the Jetson yet (`docs/adr/0008-simple-collect-page.md`). The
  emulated run says nothing about speed.
- Writer throughput on the Jetson: not measured. `mscal-bench-recording` is in the package for it; run it on the device
  before relying on 20 Hz recording of a large or colour camera (`docs/release-candidate.md`, B4).
- A package with the pylon adapter needs the pylon SDK at build time and the owner's decision to enable hardware.
- Versioning: the number is `VERSION` in `CMakeLists.txt`, and `MSCAL_VERSION_SUFFIX` beside it makes a candidate of it (`~rc1`; empty for the release). What
  comes after the candidate is not decided.
