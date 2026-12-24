# mscal — multi-sensor calibration workbench (vNext)

mscal calibrates cameras, IMUs and LiDARs, standalone or as a system, with an
auditable history: every calibration **Run** is sealed with the exact inputs it used,
every **Validation** is kept, and results become **Active** only when a user adopts them.

This is the vNext rewrite, on `main` since 2026-12-18. The previous implementation is at tag `legacy/m8h-final`
(see `docs/legacy.md`).

## Build

```
scripts/dev.sh build          # configure + build (preset "dev"; GUI on)
scripts/dev.sh test           # run unit tests
scripts/dev.sh build headless # no Qt, warnings as errors
```

Requirements: CMake ≥ 3.22, GCC ≥ 11, OpenCV 4, Eigen 3, yaml-cpp, Qt 5.15 Widgets
(or Qt 6) for the GUI. Other dependencies are fetched automatically if missing.
Machine-local settings (Qt prefix, dataset root) go in `scripts/dev.local.sh`.

## Use

GUI: `scripts/dev.sh run mscal-gui [workspace]` (File → New project / New standalone / Open).

CLI (same engine), e.g. EuRoC camera intrinsics:

```
mscal init ~/mscal/euroc && export MSCAL_WORKSPACE=~/mscal/euroc
mscal sensor add cam0 --role camera
mscal dataset import $MSCAL_DATASETS/euroc/calibration_datasets/cam_april --bind cam0=cam0
mscal workflow            # which calibrations the rig needs, in order, their state and the next step
mscal task create --sensor cam0 --dataset latest \
      --target $MSCAL_DATASETS/euroc/calibration_datasets/cam_april/april_6x6.yaml --set estimate_k3=true
mscal run latest          # Ctrl+C cancels safely
mscal validate latest     # acceptance validation (exit 3 if not passed)
mscal adopt latest        # shows the change against the current Active result
mscal status && mscal history
mscal export --slot <slot from status> --out ./export   # calibration.json, camchain/OpenCV YAML, report.html
```

Camera–IMU (`--kind camera_imu`) solves linearly by default; `--set refine=ceres` adds a nonlinear
batch refinement (needs a build with Ceres; see `docs/evidence/camera_imu.md` for when it helps).

`mscal init --standalone` creates an implicit workspace under `~/.local/share/mscal/workspaces/`.

Calibrations not solved by mscal (vendor, datasheet, another tool) can be imported with their
source and frames and used as a task input instead of the Active result:

```
mscal params import calib_cam_to_cam.txt --format kitti_cam_to_cam --select 00 \
      --kind camera_intrinsics --sensor cam0 --source-type reference_dataset --description "KITTI K_00"
mscal task create --kind lidar_camera --sensor cam0 --sensor velo --dataset latest \
      --set 'target={"type":"checkerboard_set","square_size_m":0.0995}' --input intrinsics=<par id>
```

Formats: `kitti_cam_to_cam`, `kitti_velo_to_cam`, `kalibr_camchain` (camera_intrinsics, camera_imu).

LiDAR–IMU (motion-based; record 30–60 s with rotation about every axis). ROS 1 bags are converted
offline first (development tool, needs `pip install rosbags`):

```
python3 -I scripts/convert/rosbag1_lidar_imu.py --pkgs <rosbags dir> --bag run.bag --out $MSCAL_DATASETS/seq \
      --lidar /os_cloud_node/points=lidar0 --imu /alphasense/imu=imu0 --start 10 --duration 60
mscal sensor add ouster --role lidar && mscal sensor add imu0 --role imu
mscal dataset import $MSCAL_DATASETS/seq --bind lidar0=ouster --bind imu0=imu0
mscal task create --kind lidar_imu --sensor ouster --sensor imu0 --dataset latest
```

## CI and target checks

- **Local CI (the default, no GitHub minutes):** `scripts/ci_local.sh` runs everything a push needs on this PC and writes
  one summary, `build/ci-local/summary.txt` (jobs, times, commit, skipped tests by name); exit status 0 when all passed.
  When only a download breaks, the configure is tried again, at most three times, and the summary says so
  (`scripts/cmake_configure.sh`).
  - x86_64: `headless` (-Werror) and `dev-ros2` (GUI, ROS 2 listener) with all tests, and from `dev` (GUI without the
    listener) the one test of what the page says there. Dataset tests need `MSCAL_DATASETS`.
  - ARM64 / Jetson-like, with `scripts/cross_check.sh`: cross-compiled (GCC 11 aarch64 against the Jetson-like image's
    libraries, `docker/cross-arm64`, incremental with ccache). `headless` is compiled only; `package`, the configuration
    the Debian package ships, is tested in the Jetson-like image (emulated ARM64), and the package is made from that
    same build, installed and smoke-tested (`scripts/package_check.sh`).
  - The ARM64 tests run on a real Jetson instead only when that one run is started with `--jetson`, and the Jetson is free
    (`scripts/jetson_tests.sh`); the summary says where they ran. `MSCAL_CI_JETSON=<user>@<host>` (key login) in
    `scripts/dev.local.sh` names the Jetson and never switches this on by itself: without `--jetson` nothing is connected to.
    The owner allowed this on 2026-12-24 for whenever the Jetson is free, without asking each time: for this test run only,
    nothing else on the rig. **Do not pass `--jetson` while somebody collects data there:** the script looks whether the Jetson
    is free, but cannot see a person who has closed `mscal` between two recordings. Not free: `mscal` or
    `mscal-gui` runs there, one of `aio_record`'s recorders (`python3 -m aio_record.<...>`) or a `ros2 bag record` runs, `aio_record` has had
    any child process for over 10 s, a recording file (`.db3`, `.mcap`, `.bag`, `.osf`) is seen being written, or the load, memory or disk is short (disk: 25 GB free before the start, 20 GB during the run). Drivers that only run do not count. The same is
    looked at every 3 s during the run; then the CI stops its own processes there, removes its folder (`~/mscal-ci`) and
    tests emulated, as it does when the Jetson cannot be reached or cannot run the build. Only a test that ran and failed
    there fails the CI, or one that was skipped without being allowed to, or used another `mscal` than the tested one. **What remains:** a recording that starts between two looks shares the machine with the tests for a
    few seconds; a recording made by another user's program is seen only if its command line shows it. There the CI
    never uses sudo, installs anything, opens a window, touches a sensor, a ROS topic, the hardware policy file or
    `~/mscal-calibration`, or stops a process that is not its own; it writes only in `~/mscal-ci`. The listener test and the dataset tests do not run there.
    `tests/jetson_standin.py` tries all of this without a Jetson (by hand, half a minute).
  - Tests that depend on real time (label `timing`) run in a pass of their own after the others (`scripts/ci_tests.sh`).
    A skipped test that `tests/expected_skips.txt` does not allow fails its job.
    `CollectTest.APictureTheRunDropsSupportsNothing` runs there too: 203 s alone and 250 to 420 s beside others when emulated
    (9 to 18 s on x86, 30 s on the Jetson), and it gives up after 300 s. By reading the test, not measured: its scripted camera
    searches every picture itself and then waits for a multiple of that time. Making it cheaper is open.
    A test that waits for something the live view does has its scripted camera in step with it (`ScriptedDevice::looked_at`):
    at its own pace the camera sends boards past a slow live view. These still wait a fixed time that a very slow computer could
    miss (read in the code, no such failure seen): `CollectTest.FailuresSayWhatIsWrong` (recording 200 ms after the start),
    `CollectTest.TheLiveViewDoesNotKeepAWrongGuessOfTheBoard` (at most 2000 rounds of 10 ms and a search each),
    the killed recording in `test_devices.cpp` (up to 2 s for its first file, then 1.5 s) and in `tests/e2e/test_record_recover.py`
    (2 s and 2 s, then over 200 IMU samples), and the limits of 60 to 300 s for a check to be ready.
    `Gui.LidarImuTaskRunsThroughWidgets` is near its limit when emulated: it waits at most 120 s for its LiDAR + IMU run. Measured
    on 2026-12-23, alone with 8 CPUs, six runs, all passed: that wait took 54 s at a load of 12 to 18 on the PC, and 68 to 111 s
    at a load of 50 to 90 from other programs. Beside other tests (6 jobs) it failed once at the limit. On x86 the whole test
    takes about 9 s. The simulated noise is not the cause: without and with the fixed order of the draws, in turns, 70 and 68 s,
    then 110 and 111 s. "run did not finish" on a busy PC can therefore be the load; it still counts as a failure.
  - CPUs and jobs, measured on 2026-12-22 on 4922a9b on a quiet PC, all tests of each preset. ARM64 emulated: 16 CPUs and
    8 jobs 1077 s; 32 CPUs and 8 jobs 983 s; 32 CPUs with 12 and 16 jobs 844 s and 861 s, but with one failed test each
    (`GuiLook.NotEnoughAndFailed`, `GuiLook.EnoughPassedInUse`: a defect of the page, fixed in b5a33f0; not measured again). x86_64 with 8, 12 and 16 jobs: `headless` 166, 170 and 172 s,
    `dev-ros2` 172, 179 and 184 s, nothing failed. So 8 jobs and 16 CPUs stay the default, which leaves room for other work;
    `MSCAL_DOCKER_CPUS=32` saves about a minute and a half on a quiet PC.
  - The package needs a commit: with a modified tracked file the script stops at once, or use `--no-package` while
    developing. `--quick`, `--no-arm64`, `--native-arm64` (compiled under QEMU, slow: for milestones), `--no-ros2`,
    `--no-datasets` and `--act` are explained in the script.
- `.github/workflows/ci.yml`: build + tests on x86_64 (`headless`, `dev`) and ARM64
  (`ubuntu-22.04-arm`, `headless`), **started manually only** (Actions tab, `workflow_dispatch`; pushes do
  not start runs, 2026-11-04). Dataset tests skip there. It is not the same as the local CI: it has the older jobs,
  without the ROS 2 listener and the package.
  Job `jetson-like` reproduces the Jetson's package set (device snapshot 2026-10-20, JetPack 6.2) on
  the ARM64 runner, including NVIDIA's OpenCV 4.8.0 from the Jetson apt repository — the device
  builds against 4.8.0, not Ubuntu's 4.5.4. It is not the device (no Tegra kernel, GPU, sensors).
- On the Jetson: `scripts/jetson_check.sh [headless|dev]` builds and runs the tests and writes
  `build/<preset>/jetson_check.txt` (environment + summary). It does not touch any sensor.
- Without the Jetson: `scripts/docker_check.sh [headless|dev]` runs the same check in an ARM64
  image with the Jetson's package set (`docker/jetson-like`; QEMU on x86, slow).

## Documentation

- `docs/results.md` — what mscal can calibrate, how well, against what, and what is not shown yet
- `docs/guide/collect.md` — the simple page: collect, see whether the data is enough, compute
- `docs/guide/getting-started.md` — step-by-step GUI walkthrough (Workflow page, capture, validate, adopt, result viewer, export)
- `docs/architecture.md` — layers, data model, status
- `docs/adr/` — architecture decisions
- `docs/legacy.md` — where the old code and its test baseline are
- `docs/interchange.md` — import/export formats (Kalibr, OpenCV, ROS camera_info, KITTI, mscal JSON), frames, units, time offsets
- `docs/known-issues.md` — open issues (kept open until the cause is found)
