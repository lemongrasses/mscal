#!/usr/bin/env python3
"""Dry-run test for tools/run_camera_checkerboard_smoke.py (no real images)."""

import os
import subprocess
import sys
import tempfile


def main():
    repo = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    script = os.path.join(repo, "tools", "run_camera_checkerboard_smoke.py")
    if not os.path.isfile(script):
        print("[fail] missing " + script, file=sys.stderr)
        return 1

    manifest = """dataset_type: camera_checkerboard_smoke
sensor_id: cam0
images: /fake/dataset/images
timestamp_source: none
timestamp_file: ""
checkerboard:
  inner_rows: 7
  inner_cols: 10
  square_size_m: 0.04
image:
  width: 640
  height: 480
output_root: /tmp/mscal_smoke_test
"""
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        f.write(manifest)
        manifest_path = f.name

    try:
        r = subprocess.run(
            [sys.executable, script, "--manifest", manifest_path,
             "--mscal-cli", "/fake/mscal-cli"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            universal_newlines=True,
        )
        if r.returncode != 0:
            print("[fail] dry-run exit " + str(r.returncode), file=sys.stderr)
            print(r.stderr, file=sys.stderr)
            return 1
        out = r.stdout + r.stderr
        for needle in (
            "inspect-dataset",
            "detect-targets-debug",
            "camera-calibrate",
            "/fake/dataset/images",
            "target_observations.yaml",
            "checkerboard-rows",
            "7",
        ):
            if needle not in out:
                print("[fail] output missing: " + needle, file=sys.stderr)
                return 1
        if "sidecar_csv" in out:
            print("[fail] should not enable timestamps for none", file=sys.stderr)
            return 1
    finally:
        os.unlink(manifest_path)

    # Missing required field should fail validation.
    bad = "dataset_type: camera_checkerboard_smoke\nsensor_id: cam0\n"
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        f.write(bad)
        bad_path = f.name
    try:
        r = subprocess.run(
            [sys.executable, script, "--manifest", bad_path],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            universal_newlines=True,
        )
        if r.returncode == 0:
            print("[fail] expected validation error", file=sys.stderr)
            return 1
    finally:
        os.unlink(bad_path)

    print("[pass] e2e_run_camera_checkerboard_smoke")
    return 0


if __name__ == "__main__":
    sys.exit(main())
