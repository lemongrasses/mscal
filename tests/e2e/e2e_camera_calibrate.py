#!/usr/bin/env python3
"""E2E: mscal-cli camera-calibrate (M4e/M4f observations → intrinsics + quality)."""

import math
import os
import re
import subprocess
import sys
import tempfile


EXPECTED_OUTPUTS = frozenset([
    "result.yaml",
    "quality.yaml",
    "reprojection_report.yaml",
    "artifacts.yaml",
])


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
    if grep(result_text, "success") != "true":
        print("[fail] success not true", file=sys.stderr)
        return False
    if int(grep(result_text, "view_count") or "0") <= 0:
        print("[fail] view_count", file=sys.stderr)
        return False
    return True


def verify_quality(quality_text):
    if grep(quality_text, "schema") != "mscal.quality_report.v1":
        print("[fail] quality schema mismatch", file=sys.stderr)
        return False
    status = grep(quality_text, "status")
    if status not in ("passed", "passed_with_warnings", "failed"):
        print("[fail] quality status: " + str(status), file=sys.stderr)
        return False
    if grep(quality_text, "calibration_type") != "camera_intrinsics":
        print("[fail] calibration_type", file=sys.stderr)
        return False
    if grep(quality_text, "solver_name") != "opencv_pinhole":
        print("[fail] quality solver_name", file=sys.stderr)
        return False
    return True


def verify_reprojection(reproj_text):
    if grep(reproj_text, "schema") != "mscal.camera_reprojection_report.v1":
        print("[fail] reprojection schema mismatch", file=sys.stderr)
        return False
    rmse = grep(reproj_text, "rmse_px")
    if rmse is None:
        print("[fail] rmse_px missing", file=sys.stderr)
        return False
    try:
        if not math.isfinite(float(rmse)):
            print("[fail] rmse_px not finite", file=sys.stderr)
            return False
    except ValueError:
        print("[fail] rmse_px not numeric", file=sys.stderr)
        return False
    if int(grep(reproj_text, "view_count") or "0") <= 0:
        print("[fail] reprojection view_count", file=sys.stderr)
        return False
    if int(grep(reproj_text, "total_point_count") or "0") <= 0:
        print("[fail] reprojection total_point_count", file=sys.stderr)
        return False
    if "views:" not in reproj_text:
        print("[fail] reprojection views section missing", file=sys.stderr)
        return False
    return True


def verify_artifacts(out_dir, arts_text):
    for key in ("result", "quality", "reprojection_report"):
        rel = grep(arts_text, key)
        if not rel:
            print("[fail] artifacts.yaml missing " + key, file=sys.stderr)
            return False
        path = os.path.join(out_dir, rel)
        if not os.path.isfile(path):
            print("[fail] indexed artifact missing: " + path, file=sys.stderr)
            return False
    return True


def main():
    if len(sys.argv) < 2:
        print("usage: e2e_camera_calibrate.py <mscal-cli>", file=sys.stderr)
        return 2

    cli = sys.argv[1]
    obs = fixture_path("checkerboard_calibration_synthetic.yaml")
    obs_three = fixture_path("checkerboard_calibration_three_views.yaml")
    if not os.path.isfile(obs) or not os.path.isfile(obs_three):
        print("[fail] missing calibration fixtures", file=sys.stderr)
        return 2

    # A. Success with default profile
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_") as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--solver", "opencv_pinhole",
            "--camera-model", "pinhole",
            "--profile", "default",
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
            if not verify_result(f.read()):
                return 1
        with open(os.path.join(out, "quality.yaml")) as f:
            qtext = f.read()
            if not verify_quality(qtext):
                return 1
            if grep(qtext, "status") not in ("passed", "passed_with_warnings"):
                print("[fail] expected passed/passed_with_warnings quality status",
                      file=sys.stderr)
                return 1
        with open(os.path.join(out, "reprojection_report.yaml")) as f:
            if not verify_reprojection(f.read()):
                return 1
        with open(os.path.join(out, "artifacts.yaml")) as f:
            if not verify_artifacts(out, f.read()):
                return 1

    # B. Default solver/model/profile
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_def_") as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 0:
            print("[fail] default options exit " + str(r.returncode), file=sys.stderr)
            return 1
        if not assert_exact_output_dir(out):
            return 1
        with open(os.path.join(out, "quality.yaml")) as f:
            if grep(f.read(), "profile") != "default":
                print("[fail] default profile", file=sys.stderr)
                return 1

    # B2. Relaxed profile
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_rel_") as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--profile", "relaxed",
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 0:
            print("[fail] relaxed profile exit " + str(r.returncode), file=sys.stderr)
            return 1
        if not assert_exact_output_dir(out):
            return 1
        with open(os.path.join(out, "quality.yaml")) as f:
            if grep(f.read(), "profile") != "relaxed":
                print("[fail] relaxed profile field", file=sys.stderr)
                return 1
        with open(os.path.join(out, "reprojection_report.yaml")) as f:
            if not verify_reprojection(f.read()):
                return 1
        with open(os.path.join(out, "artifacts.yaml")) as f:
            if not verify_artifacts(out, f.read()):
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

    # H. Invalid profile
    with tempfile.TemporaryDirectory() as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--profile", "unknown",
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] invalid profile expected exit 1, got " +
                  str(r.returncode), file=sys.stderr)
            return 1

    # I. Quality failure still writes artifacts (3 views, default profile)
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_qf_") as out:
        r = run_cli(cli, [
            "--observations", obs_three,
            "--image-width", "640",
            "--image-height", "480",
            "--profile", "default",
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 3:
            print("[fail] quality fail expected exit 3, got " + str(r.returncode),
                  file=sys.stderr)
            return 1
        if not assert_exact_output_dir(out):
            return 1
        with open(os.path.join(out, "quality.yaml")) as f:
            if grep(f.read(), "status") != "failed":
                print("[fail] expected quality status failed", file=sys.stderr)
                return 1
        with open(os.path.join(out, "reprojection_report.yaml")) as f:
            if not verify_reprojection(f.read()):
                return 1
        with open(os.path.join(out, "artifacts.yaml")) as f:
            if not verify_artifacts(out, f.read()):
                return 1

    # J. Empty observations → solver/validation failure (exit 3)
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
