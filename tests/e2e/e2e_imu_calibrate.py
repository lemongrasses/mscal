#!/usr/bin/env python3
"""E2E: mscal-cli imu-calibrate (M2b production workflow)."""

import os
import re
import subprocess
import sys
import tempfile


def grep(text, key):
    m = re.search(r'^\s*' + re.escape(key) + r'\s*:\s*(.+?)\s*$', text,
                  flags=re.MULTILINE)
    return m.group(1) if m else None


def run_cli(cli, args):
    return subprocess.run([cli, "imu-calibrate"] + args,
                          capture_output=True, text=True)


def assert_files(out, names):
    for name in names:
        path = os.path.join(out, name)
        if not os.path.isfile(path):
            print("[fail] missing: " + path, file=sys.stderr)
            return False
    return True


def check_success_run(cli, fixture, out, extra_args):
    proc = run_cli(cli, [
        "--imu", fixture,
        "--imu-format", "csv",
        "--sensor-id", "imu0",
        "--run-id", "test-run",
        "--profile", "relaxed",
        "--out", out,
    ] + extra_args)
    sys.stdout.write(proc.stdout)
    sys.stderr.write(proc.stderr)
    if proc.returncode != 0:
        print("[fail] exit %d" % proc.returncode, file=sys.stderr)
        return 1

    expected = [
        "result.yaml", "quality.yaml", "diagnostics.yaml",
        "artifacts.yaml", "allan_curve.csv", "allan_noise_summary.csv",
    ]
    if not assert_files(out, expected):
        return 1

    with open(os.path.join(out, "result.yaml"), encoding="utf-8") as f:
        result_text = f.read()
    with open(os.path.join(out, "artifacts.yaml"), encoding="utf-8") as f:
        arts_text = f.read()

    if "mscal.imu_noise.v1" not in result_text:
        print("[fail] result.yaml schema", file=sys.stderr)
        return 1
    if grep(result_text, "run_id") != "test-run":
        print("[fail] run_id", file=sys.stderr)
        return 1
    if "imu0" not in result_text:
        print("[fail] sensor id", file=sys.stderr)
        return 1
    for key in ("result", "quality", "diagnostics", "allan_curve",
                "allan_noise_summary"):
        if key not in arts_text:
            print("[fail] artifacts.yaml missing " + key, file=sys.stderr)
            return 1
    return 0


def main():
    if len(sys.argv) != 3:
        print("usage: e2e_imu_calibrate.py <mscal-cli> <matlab_fixture_csv>",
              file=sys.stderr)
        return 2

    cli, fixture = sys.argv[1], sys.argv[2]
    root = os.path.dirname(os.path.dirname(fixture))
    invalid_dup = os.path.join(root, "imu", "invalid_duplicate_timestamps.csv")
    invalid_col = os.path.join(root, "imu", "invalid_missing_gyro.csv")

    with tempfile.TemporaryDirectory(prefix="mscal_e2e_cal_") as out:
        if check_success_run(cli, fixture, out, []) != 0:
            return 1

    with tempfile.TemporaryDirectory(prefix="mscal_e2e_cal_auto_") as out:
        proc = run_cli(cli, [
            "--imu", fixture,
            "--imu-format", "auto",
            "--sensor-id", "imu0",
            "--run-id", "test-run-auto",
            "--profile", "relaxed",
            "--out", out,
        ])
        if proc.returncode != 0:
            print("[fail] auto format exit %d" % proc.returncode,
                  file=sys.stderr)
            return 1

    with tempfile.TemporaryDirectory(prefix="mscal_e2e_cal_badfmt_") as out:
        proc = run_cli(cli, [
            "--imu", fixture,
            "--imu-format", "rosbag1",
            "--sensor-id", "imu0",
            "--out", out,
        ])
        if proc.returncode == 0:
            print("[fail] rosbag1 should fail", file=sys.stderr)
            return 1
        if "supported" not in proc.stderr.lower() and "csv" not in proc.stderr:
            print("[fail] expected supported-format hint", file=sys.stderr)
            return 1

    with tempfile.TemporaryDirectory(prefix="mscal_e2e_cal_nodup_") as out:
        proc = run_cli(cli, [
            "--imu", invalid_dup,
            "--imu-format", "csv",
            "--sensor-id", "imu0",
            "--profile", "relaxed",
            "--out", out,
        ])
        if proc.returncode == 0:
            print("[fail] duplicate timestamps should fail", file=sys.stderr)
            return 1

    with tempfile.TemporaryDirectory(prefix="mscal_e2e_cal_badcol_") as out:
        proc = run_cli(cli, [
            "--imu", invalid_col,
            "--imu-format", "csv",
            "--sensor-id", "imu0",
            "--out", out,
        ])
        if proc.returncode == 0:
            print("[fail] missing columns should fail", file=sys.stderr)
            return 1

    proc = run_cli(cli, ["--sensor-id", "imu0", "--out", "/tmp/x"])
    if proc.returncode == 0:
        print("[fail] missing --imu should fail", file=sys.stderr)
        return 1

    print("[pass] e2e_imu_calibrate")
    return 0


if __name__ == "__main__":
    sys.exit(main())
