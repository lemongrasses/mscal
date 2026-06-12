#!/usr/bin/env python3
"""E2E: mscal-cli select-target-observations."""

import os
import re
import subprocess
import sys
import tempfile


def grep(text, key):
    m = re.search(r'^\s*' + re.escape(key) + r'\s*:\s*(.+?)\s*$', text,
                  flags=re.MULTILINE)
    return m.group(1).strip() if m else None


def fixture_path(name):
    return os.path.join(os.path.dirname(__file__), "..", "fixtures",
                        "target_observations", name)


def run_select(cli, args):
    return subprocess.run([cli, "select-target-observations"] + args,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          universal_newlines=True)


def run_calibrate(cli, args):
    return subprocess.run([cli, "camera-calibrate"] + args,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          universal_newlines=True)


def main():
    if len(sys.argv) < 2:
        print("usage: e2e_select_target_observations.py <mscal-cli>",
              file=sys.stderr)
        return 2

    cli = sys.argv[1]
    three_views = fixture_path("checkerboard_calibration_three_views.yaml")
    large_ts = fixture_path("checkerboard_large_timestamp_ns.yaml")
    synthetic = fixture_path("checkerboard_calibration_synthetic.yaml")

    for path in (three_views, large_ts, synthetic):
        if not os.path.isfile(path):
            print("[fail] missing fixture " + path, file=sys.stderr)
            return 2

    # 1. Select 3 views from three-view fixture
    with tempfile.TemporaryDirectory(prefix="mscal_sel_") as out:
        r = run_select(cli, [
            "--observations", three_views,
            "--out", out,
            "--strategy", "uniform_by_observation_order",
            "--max-views", "3",
        ])
        if r.returncode != 0:
            print("[fail] select exit " + str(r.returncode), file=sys.stderr)
            print(r.stderr, file=sys.stderr)
            return 1
        for name in ("target_observations.yaml", "selection_report.yaml",
                     "artifacts.yaml"):
            if not os.path.isfile(os.path.join(out, name)):
                print("[fail] missing " + name, file=sys.stderr)
                return 1
        with open(os.path.join(out, "selection_report.yaml")) as f:
            rep = f.read()
        if grep(rep, "schema") != "mscal.target_observation_selection_report.v1":
            print("[fail] selection_report schema", file=sys.stderr)
            return 1
        if int(grep(rep, "selected_view_count") or "0") != 3:
            print("[fail] selected_view_count", file=sys.stderr)
            return 1
        with open(os.path.join(out, "artifacts.yaml")) as f:
            arts = f.read()
        for key in ("target_observations", "selection_report"):
            rel = grep(arts, key)
            if not rel or not os.path.isfile(os.path.join(out, rel)):
                print("[fail] artifacts missing " + key, file=sys.stderr)
                return 1

    # 2. Timestamp strategy on large timestamp fixture
    with tempfile.TemporaryDirectory(prefix="mscal_sel_ts_") as out:
        r = run_select(cli, [
            "--observations", large_ts,
            "--out", out,
            "--strategy", "uniform_by_timestamp",
            "--max-views", "1",
        ])
        if r.returncode != 0:
            print("[fail] timestamp select exit " + str(r.returncode),
                  file=sys.stderr)
            return 1
        with open(os.path.join(out, "target_observations.yaml")) as f:
            obs_text = f.read()
        if "1403708994187836928" not in obs_text:
            print("[fail] EuRoC timestamp not preserved", file=sys.stderr)
            return 1

    # 3. Select then calibrate (2 views from synthetic 8-view fixture)
    with tempfile.TemporaryDirectory(prefix="mscal_sel_cal_") as sel_out:
        r = run_select(cli, [
            "--observations", synthetic,
            "--out", sel_out,
            "--strategy", "uniform_by_observation_order",
            "--max-views", "5",
        ])
        if r.returncode != 0:
            print("[fail] select for calibrate exit " + str(r.returncode),
                  file=sys.stderr)
            return 1
        with tempfile.TemporaryDirectory(prefix="mscal_sel_cal_out_") as cal_out:
            r = run_calibrate(cli, [
                "--observations",
                os.path.join(sel_out, "target_observations.yaml"),
                "--image-width", "640",
                "--image-height", "480",
                "--sensor-id", "cam0",
                "--profile", "relaxed",
                "--out", cal_out,
            ])
            if r.returncode != 0:
                print("[fail] calibrate on selected exit " + str(r.returncode),
                      file=sys.stderr)
                print(r.stderr, file=sys.stderr)
                return 1

    # 4. max_views == 0
    with tempfile.TemporaryDirectory(prefix="mscal_sel_bad_") as out:
        r = run_select(cli, [
            "--observations", three_views,
            "--out", out,
            "--strategy", "uniform_by_observation_order",
            "--max-views", "0",
        ])
        if r.returncode == 0:
            print("[fail] max_views=0 should fail", file=sys.stderr)
            return 1
        if "max-views" not in (r.stdout + r.stderr):
            print("[fail] expected max-views error message", file=sys.stderr)
            return 1

    print("[pass] e2e_select_target_observations")
    return 0


if __name__ == "__main__":
    sys.exit(main())
