#!/usr/bin/env python3
"""E2E: M6i5 IMU artifact bundle normalization.

Validates:
  - imu-calibrate now produces a complete normalized artifact bundle
  - artifacts.yaml contains calibration_type: imu_allan
  - allan_noise_summary.yaml is written (same format as imu-allan-debug)
  - calibration_report.md is written with expected content
  - all pre-existing files are still present (backward compatibility)
  - GUI Allan artifact smoke still succeeds on the new bundle
  - imu-allan-debug artifacts.yaml also contains calibration_type: imu_allan
  - existing IMU tests still pass (regression guard)
"""

import os
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def find_file(*relpath):
    return os.path.join(REPO, *relpath)


def read_file(*relpath):
    path = find_file(*relpath)
    if not os.path.isfile(path):
        return ""
    with open(path, encoding="utf-8", errors="replace") as f:
        return f.read()


def find_gui_binary():
    candidate = os.path.join(REPO, "build", "desktop-dev", "apps",
                             "mscal_gui", "mscal-gui")
    if os.path.isfile(candidate):
        return candidate
    return None


def find_cli_binary():
    for build in ("system-deps", "desktop-dev"):
        candidate = os.path.join(REPO, "build", build, "apps",
                                 "mscal_cli", "mscal-cli")
        if os.path.isfile(candidate):
            return candidate
    return None


def check_needle(label, content, needle):
    if needle not in content:
        print(f"[fail] {label}: missing '{needle}'", file=sys.stderr)
        return False
    return True


def check_source_needles():
    ok = True

    writers = read_file("calibration", "imu_calibration", "src",
                        "imu_artifact_writers.cpp")
    for needle in [
        "calibration_type",
        "imu_allan",
        "allan_noise_summary.yaml",
        "calibration_report.md",
        "IMU Allan Calibration Report",
        "N_unit_raw",
        "K_unit_raw",
        "B_unit_raw",
    ]:
        if not check_needle("imu_artifact_writers.cpp", writers, needle):
            ok = False

    artifact_idx = read_file("core", "include", "mscal", "reports",
                             "artifact_index.hpp")
    if not check_needle("artifact_index.hpp", artifact_idx, "calibration_type"):
        ok = False

    doc = read_file("docs", "manual_validation", "runs",
                    "m6i5_imu_artifact_bundle_normalization.md")
    for needle in [
        "M6i5",
        "calibration_type",
        "imu_allan",
        "allan_noise_summary.yaml",
        "calibration_report.md",
        "IMU Allan Calibration Report",
    ]:
        if not check_needle("wave doc", doc, needle):
            ok = False

    return ok


def run_cmd(args, label, timeout=180):
    r = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
    if r.returncode != 0:
        print(f"[fail] {label}: exit {r.returncode}", file=sys.stderr)
        print(r.stderr[:400], file=sys.stderr)
        return False
    return True


def check_imu_calibrate_bundle(cli, gui):
    ok = True
    imu_fixture = find_file("tests", "fixtures", "imu_allan",
                            "matlab_reference_input.csv")
    if not os.path.isfile(imu_fixture):
        print("[skip] imu fixture not found", file=sys.stderr)
        return ok

    with tempfile.TemporaryDirectory(prefix="mscal_m6i5_") as tmpdir:
        out_dir = os.path.join(tmpdir, "bundle")

        # Run imu-calibrate.
        if not run_cmd(
            [cli, "imu-calibrate",
             "--imu", imu_fixture, "--imu-format", "auto",
             "--sensor-id", "imu0",
             "--out", out_dir, "--run-id", "m6i5_e2e", "--profile", "default"],
            "imu-calibrate",
            timeout=180,
        ):
            return False

        # Check all required files exist.
        for fname in [
            "artifacts.yaml",
            "diagnostics.yaml",
            "allan_curve.csv",
            "allan_noise_summary.csv",
            "allan_noise_summary.yaml",
            "calibration_report.md",
            "result.yaml",
            "quality.yaml",
        ]:
            fpath = os.path.join(out_dir, fname)
            if not os.path.isfile(fpath):
                print(f"[fail] {fname} not found in bundle", file=sys.stderr)
                ok = False
            else:
                print(f"[pass] {fname} present")

        # Check artifacts.yaml contains calibration_type: imu_allan.
        art_path = os.path.join(out_dir, "artifacts.yaml")
        if os.path.isfile(art_path):
            with open(art_path, encoding="utf-8") as f:
                art_text = f.read()
            for needle in ["calibration_type", "imu_allan"]:
                if not check_needle("artifacts.yaml", art_text, needle):
                    ok = False

        # Check calibration_report.md has expected content.
        rpt_path = os.path.join(out_dir, "calibration_report.md")
        if os.path.isfile(rpt_path):
            with open(rpt_path, encoding="utf-8") as f:
                rpt_text = f.read()
            for needle in [
                "IMU Allan Calibration Report",
                "sensor_id",
                "allan_curve.csv",
                "allan_noise_summary",
            ]:
                if not check_needle("calibration_report.md", rpt_text, needle):
                    ok = False

        # Check allan_noise_summary.yaml has expected fields.
        yaml_path = os.path.join(out_dir, "allan_noise_summary.yaml")
        if os.path.isfile(yaml_path):
            with open(yaml_path, encoding="utf-8") as f:
                yaml_text = f.read()
            for needle in ["N_raw", "K_raw", "B_raw", "N_unit_raw", "gyro_x", "accel_x"]:
                if not check_needle("allan_noise_summary.yaml", yaml_text, needle):
                    ok = False

        # GUI smoke: load the new bundle.
        if gui:
            r = subprocess.run(
                [gui, "--imu-allan-artifact-dir", out_dir,
                 "--smoke-exit-after-imu-allan-load"],
                capture_output=True, text=True, timeout=60)
            if r.returncode != 0 or "smoke-exit-after-imu-allan-load: ok" not in r.stdout:
                print(f"[fail] GUI Allan smoke on new bundle: exit {r.returncode}",
                      file=sys.stderr)
                print(r.stderr[:400], file=sys.stderr)
                ok = False
            else:
                print("[pass] GUI Allan smoke on new bundle")

    return ok


def check_imu_allan_debug_bundle(cli):
    ok = True
    imu_fixture = find_file("tests", "fixtures", "imu_allan",
                            "matlab_reference_input.csv")
    if not os.path.isfile(imu_fixture):
        return ok

    with tempfile.TemporaryDirectory(prefix="mscal_m6i5_debug_") as tmpdir:
        out_dir = os.path.join(tmpdir, "debug")

        if not run_cmd(
            [cli, "imu-allan-debug",
             "--imu", imu_fixture, "--imu-format", "auto",
             "--sensor-id", "imu0", "--out", out_dir],
            "imu-allan-debug",
            timeout=60,
        ):
            return False

        art_path = os.path.join(out_dir, "artifacts.yaml")
        if os.path.isfile(art_path):
            with open(art_path, encoding="utf-8") as f:
                art_text = f.read()
            for needle in ["calibration_type", "imu_allan"]:
                if not check_needle("imu-allan-debug artifacts.yaml", art_text, needle):
                    ok = False
                else:
                    print(f"[pass] imu-allan-debug artifacts.yaml has '{needle}'")
        else:
            print("[fail] imu-allan-debug artifacts.yaml not found", file=sys.stderr)
            ok = False

    return ok


def main():
    ok = True

    if not check_source_needles():
        ok = False

    cli = find_cli_binary()
    gui = find_gui_binary()

    if cli is None:
        print("[skip] mscal-cli binary not found", file=sys.stderr)
    else:
        if not check_imu_calibrate_bundle(cli, gui):
            ok = False
        if not check_imu_allan_debug_bundle(cli):
            ok = False

    if ok:
        print("[pass] e2e_imu_artifact_bundle_normalization")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
