#!/usr/bin/env python3
"""Offline device system test: a rig rehearsed without hardware (docs/devices.md, ADR-0007), known answer.

A synthetic camera-IMU recording on one ideal clock (camera 20 Hz, IMU 200 Hz on one rigid body in front of a
checkerboard, known T_cam_imu; rig_sim) is replayed through the device interface with **simulated device clocks**:
each stream gets its own clock (offset, drift, stamp noise) and a host receive latency with jitter, as a live rig
would. It is recorded on host receive time (`mscal record --replay ... --simulate-clock`), imported, and analysed:

- `dataset timing` fits each device clock against the time base from device_stamps.csv: the drift, the device stamp
  at the first sample and the receive-time scatter must match what was injected;
- camera_imu estimates the constant offset left in host receive time, which is the difference of the mean receive
  latencies (Kalibr convention t_imu = t_cam + shift: the camera arriving later than the IMU -> negative shift), and
  T_cam_imu.

Recording on the devices' own time is refused (two clocks). Simulated devices only; no hardware.

usage: test_device_system.py <path to mscal>
"""

import json
import math
import os
import shutil
import sys

from mscal_e2e import SKIP, Cli, check

try:
    import cv2
    import numpy as np
except ImportError:
    print("python3 OpenCV not available; skipping")
    sys.exit(SKIP)
from rig_sim import R_CI_VEC, T_CI, board_texture, camera_pose, imu_at, render_pose, rod  # noqa: E402
from test_cli_synthetic import COLS, ROWS, SQ, render  # noqa: E402

T0 = 1_700_000_000_000_000_000
LENGTH_S = 12.0
AREA_PX = 250
# Injected clocks: offset [s], drift [ppm], receive latency [s], latency jitter [s] (half-normal), stamp noise [s].
CAM = (1234.5, 0.0, 0.008, 0.0005, 20e-6)
IMU = (87.25, 30.0, 0.002, 0.0002, 2e-6)
HALF_NORMAL_MEAN, HALF_NORMAL_STD = math.sqrt(2 / math.pi), math.sqrt(1 - 2 / math.pi)


def write_asl(root, frames, imu_rows=None):
    """frames: [(t_ns, gray image)]; imu_rows: [(t_ns, gyro, acc)]."""
    cam = os.path.join(root, "mav0", "cam0")
    os.makedirs(os.path.join(cam, "data"))
    with open(os.path.join(cam, "data.csv"), "w") as f:
        f.write("#timestamp [ns],filename\n")
        for t, g in frames:
            cv2.imwrite(os.path.join(cam, "data", f"{t}.png"), g)
            f.write(f"{t},{t}.png\n")
    if imu_rows:
        os.makedirs(os.path.join(root, "mav0", "imu0"))
        with open(os.path.join(root, "mav0", "imu0", "data.csv"), "w") as f:
            f.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                    "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")
            for t, w, a in imu_rows:
                f.write(f"{t},{w[0]:.17g},{w[1]:.17g},{w[2]:.17g},{a[0]:.17g},{a[1]:.17g},{a[2]:.17g}\n")


def angle_deg(Ra, Rb):
    return math.degrees(np.linalg.norm(cv2.Rodrigues(np.asarray(Ra).T @ np.asarray(Rb))[0]))


def clock_arg(name, c):
    return f"{name}={c[0]},{c[1]},{c[2]},{c[3]},{c[4]}"


def main():
    cli = Cli(sys.argv[1], "device_system")
    try:
        # Intrinsics recording (board in 30 poses) and the ideal camera-IMU recording.
        frames_dir = os.path.join(cli.root, "frames")
        os.makedirs(frames_dir)
        render(frames_dir)
        shots = sorted(os.listdir(frames_dir))
        write_asl(os.path.join(cli.root, "intr"),
                  [(T0 + i * 500_000_000, cv2.imread(os.path.join(frames_dir, f), cv2.IMREAD_GRAYSCALE)) for i, f in enumerate(shots)])
        tex, A = board_texture()
        frames = [(T0 + i * 50_000_000, render_pose(tex, A, *camera_pose(i * 0.05))) for i in range(int(LENGTH_S * 20))]
        imu_rows = [(T0 + k * 5_000_000, *imu_at(k / 200.0)) for k in range(int(LENGTH_S * 200))]
        truth = os.path.join(cli.root, "truth")
        write_asl(truth, frames, imu_rows)
        shutil.rmtree(frames_dir)

        # The rig, rehearsed: each device on its own clock, recorded on host receive time.
        rec = os.path.join(cli.root, "rec")
        cli("record", "--replay", truth, "--reader", "euroc_asl", "--time-base", "device", "--out", os.path.join(cli.root, "refused"),
            "--simulate-clock", clock_arg("cam0", CAM), "--simulate-clock", clock_arg("imu0", IMU), "--min-free-mb", "1", expect=1)
        cli("record", "--replay", truth, "--reader", "euroc_asl", "--out", os.path.join(cli.root, "refused2"),
            "--simulate-clock", clock_arg("cam9", CAM), "--min-free-mb", "1", expect=1)  # no such stream
        cli("record", "--replay", truth, "--reader", "euroc_asl", "--out", os.path.join(cli.root, "refused3"),
            "--simulate-clock", "cam0=1,2", "--min-free-mb", "1", expect=1)  # too few values
        cli("record", "--replay", truth, "--reader", "euroc_asl", "--speed", "1,5", "--out", os.path.join(cli.root, "refused4"),
            "--min-free-mb", "1", expect=104)  # a decimal comma: refused, not read as 15 (some versions of CLI11 do)
        check(not os.path.exists(os.path.join(cli.root, "refused4")), "a refused command line made a folder")
        out = cli("record", "--replay", truth, "--reader", "euroc_asl", "--speed", "0", "--out", rec, "--min-free-mb", "1",
                  "--simulate-clock", clock_arg("cam0", CAM), "--simulate-clock", clock_arg("imu0", IMU))
        check("state complete" in out and "dropped 0 (queue)" in out, out)
        with open(os.path.join(rec, "capture.json")) as f:
            m = json.load(f)
        check(m["time_base"]["data_csv"] == "host_receive", m["time_base"])
        check({s["name"]: s["device_clock"] for s in m["streams"]} == {"cam0": "simulated:cam0", "imu0": "simulated:imu0"}, m["streams"])

        cli("init", cli.ws)
        cli("sensor", "add", "cam", "--role", "camera")
        cli("sensor", "add", "imu", "--role", "imu")
        cli("dataset", "import", os.path.join(cli.root, "intr"), "--reader", "euroc_asl", "--bind", "cam0=cam")
        target = json.dumps({"type": "checkerboard", "rows": ROWS, "cols": COLS, "square_size_m": SQ})
        cli("task", "create", "--sensor", "cam", "--dataset", "latest", "--set", f"target={target}")
        cli("run", "latest")
        task_i = cli.latest_run()["task_id"]
        cli("task", "acceptance", task_i, "--threshold", f"radial_coverage={AREA_PX}")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        cli("adopt", "latest", "--yes")

        cli("dataset", "import", rec, "--reader", "euroc_asl", "--bind", "cam0=cam", "--bind", "imu0=imu")
        timing = json.loads(cli("dataset", "timing", "latest", "--json"))
        print(cli("dataset", "timing", "latest"))
        dc = timing["device_clocks"]
        for name, c in (("cam0", CAM), ("imu0", IMU)):
            d = dc[name]
            # Slope uncertainty of the fit: receive scatter over the recording's span.
            n = d["samples"]
            sd_expected = c[3] * HALF_NORMAL_STD
            drift_tol = 5 * math.hypot(sd_expected, c[4]) / (LENGTH_S * math.sqrt(n / 12.0)) * 1e6 + 1.0
            check(abs(d["drift_ppm"] - c[1]) < drift_tol, f"{name}: drift {d['drift_ppm']:.2f} ppm, injected {c[1]} (tol {drift_tol:.1f})")
            # The fit's line runs through the mean receive latency: device stamp at the first sample within a few
            # latency-jitter steps of the injected offset (the first sample is at dataset time 0 for both streams).
            check(abs(d["device_first_s"] - c[0]) < 0.005, f"{name}: device stamp at the first sample {d['device_first_s']:.6f} s, injected {c[0]}")
            check(0.5 * sd_expected < d["residual_std_ms"] * 1e-3 < 2.0 * sd_expected + 3 * c[4],
                  f"{name}: residual std {d['residual_std_ms']:.3f} ms, expected about {sd_expected * 1e3:.3f} ms")
            print(f"{name}: drift {d['drift_ppm']:+.2f} ppm (injected {c[1]:+.1f}), device stamp at start {d['device_first_s']:.4f} s "
                  f"(injected {c[0]}), receive scatter {d['residual_std_ms']:.3f} ms (expected {sd_expected * 1e3:.3f})")

        cli("task", "create", "--kind", "camera_imu", "--sensor", "cam", "--sensor", "imu", "--dataset", "latest",
            "--set", f"target={target}")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        T = run["result"]["T_cam_imu"]
        rot = angle_deg(rod(R_CI_VEC), T["rotation"])
        dt_mm = 1e3 * float(np.linalg.norm(np.array(T["translation"]) - T_CI))
        shift_ms = run["result"]["timeshift_cam_imu_s"] * 1e3
        # Host receive time = true time + latency (+ half-normal jitter): t_imu = t_cam + (L_imu - L_cam).
        expected_ms = ((IMU[2] + IMU[3] * HALF_NORMAL_MEAN) - (CAM[2] + CAM[3] * HALF_NORMAL_MEAN)) * 1e3
        print(f"camera-IMU on host receive time: rotation {rot:.3f} deg, translation {dt_mm:.1f} mm from the known T_cam_imu; "
              f"time shift {shift_ms:+.2f} ms (receive latencies injected: camera {CAM[2] * 1e3:.0f} ms, IMU {IMU[2] * 1e3:.0f} ms "
              f"-> expected {expected_ms:+.2f} ms)")
        check(rot < 0.5 and dt_mm < 20.0, (rot, dt_mm))
        check(abs(shift_ms - expected_ms) < 1.5, f"time shift {shift_ms:+.2f} ms, expected {expected_ms:+.2f} ms")
        out = cli("validate", "latest")
        print(out.splitlines()[0])
        check(": passed" in out.splitlines()[0], out)
        print("device system (simulated clocks): replay -> record on host time -> import -> timing (device clocks) -> "
              "intrinsics -> camera_imu -> validate: OK")
    finally:
        cli.cleanup()


if __name__ == "__main__":
    main()
