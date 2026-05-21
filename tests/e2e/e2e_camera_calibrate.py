#!/usr/bin/env python3
"""E2E: mscal-cli camera-calibrate (M4e minimal observations → intrinsics)."""

import os
import re
import subprocess
import sys
import tempfile


EXPECTED_OUTPUTS = frozenset(["result.yaml", "artifacts.yaml"])


def grep(text, key):
    m = re.search(r'^\s*' + re.escape(key) + r'\s*:\s*(.+?)\s*$', text,
                  flags=re.MULTILINE)
    return m.group(1).strip() if m else None


def run_cli(cli, args):
    return subprocess.run([cli, "camera-calibrate"] + args,
                            capture_output=True, text=True)


def fixture_path(name):
    return os.path.join(os.path.dirname(__file__), "..", "fixtures",
                        "target_observations", name)


def assert_exact_output_dir(out_dir):
    names = set(os.listdir(out_dir))
    if names != EXPECTED_OUTPUTS:
        print("[fail] unexpected output dir: " + ", ".join(sorted(names)),
              file=sys.stderr)
        return False
    return True


def verify_result(result_text):
    if grep(result_text, "schema") != "mscal.camera_intrinsics.v1":
        print("[fail] result schema mismatch", file=sys.stderr)
        return False
    if grep(result_text, "solver_name") != "opencv_pinhole":
        print("[fail] solver_name mismatch", file=sys.stderr)
        return False
    if grep(result_text, "camera_model") != "pinhole":
        print("[fail] camera_model mismatch", file=sys.stderr)
        return False
    if grep(result_text, "success") != "true":
        print("[fail] success not true", file=sys.stderr)
        return False
    for key in ("fx", "fy", "cx", "cy", "rms_reprojection_error"):
        val = grep(result_text, key)
        if val is None:
            # intrinsics nested under intrinsics:
            val = grep(result_text, key)
        if val is None and key in ("fx", "fy", "cx", "cy"):
            block = re.search(r'intrinsics:\s*\n((?:\s+.+\n)+)',
                              result_text)
            if block and key + ":" in block.group(1):
                val = grep(block.group(1), key)
        if val is None:
            print("[fail] missing " + key, file=sys.stderr)
            return False
        try:
            float(val)
        except ValueError:
            print("[fail] non-numeric " + key + ": " + val, file=sys.stderr)
            return False
    if int(grep(result_text, "observation_count") or "0") <= 0:
        print("[fail] observation_count", file=sys.stderr)
        return False
    if int(grep(result_text, "view_count") or "0") <= 0:
        print("[fail] view_count", file=sys.stderr)
        return False
    return True


def verify_artifacts(out_dir, arts_text):
    rel = grep(arts_text, "result")
    if not rel:
        print("[fail] artifacts.yaml missing result key", file=sys.stderr)
        return False
    path = os.path.join(out_dir, rel)
    if not os.path.isfile(path):
        print("[fail] indexed result missing: " + path, file=sys.stderr)
        return False
    return True


def main():
    if len(sys.argv) < 2:
        print("usage: e2e_camera_calibrate.py <mscal-cli>", file=sys.stderr)
        return 2

    cli = sys.argv[1]
    obs = fixture_path("checkerboard_calibration_synthetic.yaml")
    if not os.path.isfile(obs):
        print("[fail] missing fixture: " + obs, file=sys.stderr)
        return 2

    # A. Success
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_") as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--solver", "opencv_pinhole",
            "--camera-model", "pinhole",
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 0:
            print("[fail] success case exit " + str(r.returncode), file=sys.stderr)
            print(r.stderr, file=sys.stderr)
            return 1
        if not assert_exact_output_dir(out):
            return 1
        with open(os.path.join(out, "result.yaml")) as f:
            result_text = f.read()
        if not verify_result(result_text):
            return 1
        with open(os.path.join(out, "artifacts.yaml")) as f:
            arts_text = f.read()
        if not verify_artifacts(out, arts_text):
            return 1

    # B. Default solver/model
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_def_") as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 0:
            print("[fail] default solver exit " + str(r.returncode), file=sys.stderr)
            return 1
        with open(os.path.join(out, "result.yaml")) as f:
            if grep(f.read(), "solver_name") != "opencv_pinhole":
                print("[fail] default solver_name", file=sys.stderr)
                return 1

    # C. Missing observations file
    r = run_cli(cli, [
        "--observations", "/nonexistent/mscal_observations.yaml",
        "--image-width", "640",
        "--image-height", "480",
        "--out", tempfile.gettempdir(),
    ])
    if r.returncode != 2:
        print("[fail] missing file expected exit 2, got " + str(r.returncode),
              file=sys.stderr)
        return 1

    # D. Invalid image size
    with tempfile.TemporaryDirectory() as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "0",
            "--image-height", "480",
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] invalid width expected exit 1", file=sys.stderr)
            return 1

    # E. Invalid observations YAML
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        f.write("schema: wrong.schema.v0\nobservations: []\n")
        bad_yaml = f.name
    try:
        with tempfile.TemporaryDirectory() as out:
            r = run_cli(cli, [
                "--observations", bad_yaml,
                "--image-width", "640",
                "--image-height", "480",
                "--out", out,
            ])
            if r.returncode != 2:
                print("[fail] bad schema expected exit 2, got " +
                      str(r.returncode), file=sys.stderr)
                return 1
    finally:
        os.unlink(bad_yaml)

    # F. Unsupported solver
    with tempfile.TemporaryDirectory() as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--solver", "does_not_exist",
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] unsupported solver expected exit 1, got " +
                  str(r.returncode), file=sys.stderr)
            return 1

    # G. Sensor ID mismatch
    with tempfile.TemporaryDirectory() as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--sensor-id", "cam1",
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] sensor mismatch expected exit 1, got " +
                  str(r.returncode), file=sys.stderr)
            return 1

    # H. Empty observations → calibration failure (exit 3)
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        f.write("""schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: checkerboard
target_config:
  checkerboard_rows: 7
  checkerboard_cols: 10
  square_size: 0.04
observations: []
""")
        empty_obs = f.name
    try:
        with tempfile.TemporaryDirectory() as out:
            r = run_cli(cli, [
                "--observations", empty_obs,
                "--image-width", "640",
                "--image-height", "480",
                "--out", out,
            ])
            if r.returncode != 3:
                print("[fail] empty observations expected exit 3, got " +
                      str(r.returncode), file=sys.stderr)
                return 1
    finally:
        os.unlink(empty_obs)

    print("[pass] e2e_camera_calibrate")
    return 0


if __name__ == "__main__":
    sys.exit(main())
