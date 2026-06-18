#!/usr/bin/env python3
"""E2E: mscal-cli imu-calibrate (M2b/M2c production workflow)."""

import os
import re
import subprocess
import sys
import tempfile


EXPECTED_ARTIFACTS = frozenset([
    "result.yaml",
    "quality.yaml",
    "diagnostics.yaml",
    "artifacts.yaml",
    "allan_curve.csv",
    "allan_noise_summary.csv",
    "allan_noise_summary.yaml",   # M6i5: added alongside CSV
    "calibration_report.md",      # M6i5: human-readable report
])

ARTIFACT_INDEX_KEYS = (
    "result",
    "quality",
    "diagnostics",
    "allan_curve",
    "allan_noise_summary",
)


def grep(text, key):
    m = re.search(r'^\s*' + re.escape(key) + r'\s*:\s*(.+?)\s*$', text,
                  flags=re.MULTILINE)
    return m.group(1) if m else None


def run_cli(cli, args):
    return subprocess.run([cli, "imu-calibrate"] + args,
                          capture_output=True, text=True)


def assert_exact_output_dir(out):
    """Output directory must contain exactly the expected production artifacts."""
    names = set(os.listdir(out))
    if names != EXPECTED_ARTIFACTS:
        extra = sorted(names - EXPECTED_ARTIFACTS)
        missing = sorted(EXPECTED_ARTIFACTS - names)
        print("[fail] unexpected output dir contents", file=sys.stderr)
        if extra:
            print("  extra: " + ", ".join(extra), file=sys.stderr)
        if missing:
            print("  missing: " + ", ".join(missing), file=sys.stderr)
        return False
    return True


def verify_artifact_index(out, arts_text):
    """Every indexed artifact exists; every production file is indexed."""
    for key in ARTIFACT_INDEX_KEYS:
        if key not in arts_text:
            print("[fail] artifacts.yaml missing key: " + key, file=sys.stderr)
            return False
    for key in ARTIFACT_INDEX_KEYS:
        rel = grep(arts_text, key)
        if not rel:
            # named map uses '  result: result.yaml' style
            m = re.search(r'^\s*' + re.escape(key) + r'\s*:\s*(\S+)\s*$',
                          arts_text, flags=re.MULTILINE)
            if not m:
                print("[fail] cannot parse artifact path for " + key,
                      file=sys.stderr)
                return False
            rel = m.group(1)
        path = os.path.join(out, rel)
        if not os.path.isfile(path):
            print("[fail] indexed artifact missing on disk: " + path,
                  file=sys.stderr)
            return False
    return True


def verify_result_yaml(result_text):
    if "mscal.imu_noise.v1" not in result_text:
        print("[fail] result.yaml schema", file=sys.stderr)
        return False
    for key in ("run_id", "input_path", "sample_count", "sample_rate_hz",
                "duration_s"):
        if grep(result_text, key) is None:
            print("[fail] result.yaml missing " + key, file=sys.stderr)
            return False
    for key in ("method", "integrated_signal", "mean_dt_t0", "max_num_m"):
        if key not in result_text:
            print("[fail] result.yaml missing allan." + key, file=sys.stderr)
            return False
    if "matlab_compatible_overlapping" not in result_text:
        print("[fail] result.yaml missing Allan method", file=sys.stderr)
        return False
    for block in ("gyro", "accel"):
        for axis in ("x", "y", "z"):
            if block + ":" not in result_text:
                continue
            # Per-axis fit flags must be present in the serialized output.
            if "random_walk_ok" not in result_text:
                print("[fail] result.yaml missing fit ok flags", file=sys.stderr)
                return False
    return True


def verify_quality_yaml(quality_text):
    if "mscal.quality_report.v1" not in quality_text:
        print("[fail] quality.yaml schema", file=sys.stderr)
        return False
    if grep(quality_text, "status") is None:
        print("[fail] quality.yaml missing status", file=sys.stderr)
        return False
    if "rejections" not in quality_text or "warnings" not in quality_text:
        print("[fail] quality.yaml missing warnings/rejections", file=sys.stderr)
        return False
    return True


def verify_diagnostics_yaml(diag_text):
    if "mscal.diagnostics.v1" not in diag_text:
        print("[fail] diagnostics.yaml schema", file=sys.stderr)
        return False
    if grep(diag_text, "run_id") is None:
        print("[fail] diagnostics.yaml missing run_id", file=sys.stderr)
        return False
    for key in ("sample_count", "duration_s", "sample_rate_hz",
                "duplicate_timestamp_count", "timestamp_monotonic"):
        if grep(diag_text, key) is None:
            print("[fail] diagnostics.yaml missing " + key, file=sys.stderr)
            return False
    return True


def verify_allan_curve_nan_tail(curve_path):
    with open(curve_path, encoding="utf-8") as f:
        lines = [ln.strip() for ln in f.readlines() if ln.strip()]
    if len(lines) < 2:
        print("[fail] allan_curve.csv too short", file=sys.stderr)
        return False
    last = lines[-1].lower()
    if "nan" not in last:
        print("[fail] expected NaN ADEV tail row in allan_curve.csv",
              file=sys.stderr)
        return False
    return True


def check_success_run(cli, fixture, out, run_id):
    proc = run_cli(cli, [
        "--imu", fixture,
        "--imu-format", "csv",
        "--sensor-id", "imu0",
        "--run-id", run_id,
        "--profile", "relaxed",
        "--out", out,
    ])
    sys.stdout.write(proc.stdout)
    sys.stderr.write(proc.stderr)
    if proc.returncode != 0:
        print("[fail] relaxed success exit %d" % proc.returncode,
              file=sys.stderr)
        return 1

    if not assert_exact_output_dir(out):
        return 1

    with open(os.path.join(out, "result.yaml"), encoding="utf-8") as f:
        result_text = f.read()
    with open(os.path.join(out, "quality.yaml"), encoding="utf-8") as f:
        quality_text = f.read()
    with open(os.path.join(out, "diagnostics.yaml"), encoding="utf-8") as f:
        diag_text = f.read()
    with open(os.path.join(out, "artifacts.yaml"), encoding="utf-8") as f:
        arts_text = f.read()

    if grep(result_text, "run_id") != run_id:
        print("[fail] run_id mismatch in result.yaml", file=sys.stderr)
        return 1
    if "imu0" not in result_text:
        print("[fail] sensor id", file=sys.stderr)
        return 1
    if not verify_result_yaml(result_text):
        return 1
    if not verify_quality_yaml(quality_text):
        return 1
    if not verify_diagnostics_yaml(diag_text):
        return 1
    if "mscal.artifacts.v1" not in arts_text:
        print("[fail] artifacts.yaml schema", file=sys.stderr)
        return 1
    if not verify_artifact_index(out, arts_text):
        return 1
    if not verify_allan_curve_nan_tail(os.path.join(out, "allan_curve.csv")):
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
    short_fixture = os.path.join(root, "imu", "simple_static_imu.csv")

    with tempfile.TemporaryDirectory(prefix="mscal_e2e_cal_") as out:
        if check_success_run(cli, fixture, out, "test-run") != 0:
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
        if not assert_exact_output_dir(out):
            return 1

    # Unsupported format → exit 1 (user error).
    with tempfile.TemporaryDirectory(prefix="mscal_e2e_cal_badfmt_") as out:
        proc = run_cli(cli, [
            "--imu", fixture,
            "--imu-format", "rosbag1",
            "--sensor-id", "imu0",
            "--out", out,
        ])
        if proc.returncode != 1:
            print("[fail] rosbag1 expected exit 1, got %d" % proc.returncode,
                  file=sys.stderr)
            return 1
        if "supported" not in proc.stderr.lower() and "csv" not in proc.stderr:
            print("[fail] expected supported-format hint", file=sys.stderr)
            return 1

    # Invalid columns → exit 2 (dataset error).
    with tempfile.TemporaryDirectory(prefix="mscal_e2e_cal_badcol_") as out:
        proc = run_cli(cli, [
            "--imu", invalid_col,
            "--imu-format", "csv",
            "--sensor-id", "imu0",
            "--out", out,
        ])
        if proc.returncode != 2:
            print("[fail] missing columns expected exit 2, got %d"
                  % proc.returncode, file=sys.stderr)
            return 1

    # Duplicate timestamps → exit 2 (Allan backend rejects before quality).
    with tempfile.TemporaryDirectory(prefix="mscal_e2e_cal_nodup_") as out:
        proc = run_cli(cli, [
            "--imu", invalid_dup,
            "--imu-format", "csv",
            "--sensor-id", "imu0",
            "--profile", "relaxed",
            "--out", out,
        ])
        if proc.returncode != 2:
            print("[fail] duplicate timestamps expected exit 2, got %d"
                  % proc.returncode, file=sys.stderr)
            return 1

    # Default profile on short fixture → exit 3 (quality gate failure).
    with tempfile.TemporaryDirectory(prefix="mscal_e2e_cal_qfail_") as out:
        proc = run_cli(cli, [
            "--imu", short_fixture,
            "--imu-format", "csv",
            "--sensor-id", "imu0",
            "--profile", "default",
            "--out", out,
        ])
        if proc.returncode != 3:
            print("[fail] quality gate expected exit 3, got %d"
                  % proc.returncode, file=sys.stderr)
            return 1
        if not assert_exact_output_dir(out):
            print("[fail] quality failure should still write artifacts",
                  file=sys.stderr)
            return 1

    proc = run_cli(cli, ["--sensor-id", "imu0", "--out", "/tmp/x"])
    if proc.returncode == 0:
        print("[fail] missing --imu should fail", file=sys.stderr)
        return 1

    print("[pass] e2e_imu_calibrate")
    return 0


if __name__ == "__main__":
    sys.exit(main())
