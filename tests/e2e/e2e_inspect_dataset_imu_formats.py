#!/usr/bin/env python3
"""E2E: mscal-cli inspect-dataset --imu --imu-format <auto|csv|rosbag1>.

Verifies the M1b adapter abstraction at the CLI surface:
  - --imu-format absent (defaults to auto) → exit 0
  - --imu-format auto                       → exit 0
  - --imu-format csv                        → exit 0
  - --imu-format rosbag1 (unsupported)      → non-zero exit + useful msg
  - Every successful run produces diagnostics.yaml + artifacts.yaml with
    the canonical schema markers and the expected dataset-level fields.

Driven by CTest from tests/CMakeLists.txt. Uses only the Python 3
standard library so it runs on any platform CTest itself runs on.
"""

import os
import re
import subprocess
import sys
import tempfile


def grep(text, key):
    m = re.search(r'^\s*' + re.escape(key) + r'\s*:\s*(.+?)\s*$', text,
                  flags=re.MULTILINE)
    return m.group(1) if m else None


def run_cli(cli, args, expect_ok=True):
    proc = subprocess.run([cli] + args, capture_output=True, text=True)
    sys.stdout.write(proc.stdout)
    sys.stderr.write(proc.stderr)
    if expect_ok and proc.returncode != 0:
        print("[fail] mscal-cli %s exited %d" % (args, proc.returncode),
              file=sys.stderr)
        return None
    return proc


def check_outputs(out_dir, expected_samples):
    diag = os.path.join(out_dir, "diagnostics.yaml")
    arts = os.path.join(out_dir, "artifacts.yaml")
    for p in (diag, arts):
        if not os.path.isfile(p):
            print("[fail] missing artifact: " + p, file=sys.stderr)
            return False

    with open(diag, "r", encoding="utf-8") as f:
        diag_text = f.read()
    with open(arts, "r", encoding="utf-8") as f:
        arts_text = f.read()

    if "mscal.diagnostics.v1" not in diag_text:
        print("[fail] diagnostics.yaml missing schema marker",
              file=sys.stderr)
        return False
    if "mscal.artifacts.v1" not in arts_text:
        print("[fail] artifacts.yaml missing schema marker",
              file=sys.stderr)
        return False

    sample_count = grep(diag_text, "sample_count")
    if sample_count is None or int(sample_count) != expected_samples:
        print("[fail] expected %d samples, got %r" %
              (expected_samples, sample_count), file=sys.stderr)
        return False

    required = (
        "input_path",
        "sensor",
        "sample_count",
        "duration_s",
        "sample_rate_hz",
        "timestamp_monotonic",
        "duplicate_timestamp_count",
        "gap_count",
        "inferred_time_unit",
    )
    for key in required:
        if key not in diag_text:
            print("[fail] diagnostics.yaml missing field: %s" % key,
                  file=sys.stderr)
            return False

    if "diagnostics.yaml" not in arts_text:
        print("[fail] artifacts.yaml does not reference diagnostics.yaml",
              file=sys.stderr)
        return False
    return True


def main():
    if len(sys.argv) != 3:
        print("usage: e2e_inspect_dataset_imu_formats.py <mscal-cli> <fixture>",
              file=sys.stderr)
        return 2

    cli, fixture = sys.argv[1], sys.argv[2]
    if not os.access(cli, os.X_OK):
        print("[fail] not executable: " + cli, file=sys.stderr)
        return 1
    if not os.path.isfile(fixture):
        print("[fail] fixture missing: " + fixture, file=sys.stderr)
        return 1
    expected_samples = 10

    # 1) no --imu-format (back-compat default = auto)
    with tempfile.TemporaryDirectory(prefix="mscal_e2e_default_") as out:
        if run_cli(cli, ["inspect-dataset",
                         "--imu", fixture,
                         "--sensor-id", "imu0",
                         "--out", out]) is None:
            return 1
        if not check_outputs(out, expected_samples):
            return 1

    # 2) --imu-format auto
    with tempfile.TemporaryDirectory(prefix="mscal_e2e_auto_") as out:
        if run_cli(cli, ["inspect-dataset",
                         "--imu", fixture,
                         "--imu-format", "auto",
                         "--sensor-id", "imu0",
                         "--out", out]) is None:
            return 1
        if not check_outputs(out, expected_samples):
            return 1

    # 3) --imu-format csv
    with tempfile.TemporaryDirectory(prefix="mscal_e2e_csv_") as out:
        if run_cli(cli, ["inspect-dataset",
                         "--imu", fixture,
                         "--imu-format", "csv",
                         "--sensor-id", "imu0",
                         "--out", out]) is None:
            return 1
        if not check_outputs(out, expected_samples):
            return 1

    # 4) --imu-format rosbag1 → non-zero exit + helpful message
    with tempfile.TemporaryDirectory(prefix="mscal_e2e_rosbag1_") as out:
        proc = subprocess.run([cli, "inspect-dataset",
                               "--imu", fixture,
                               "--imu-format", "rosbag1",
                               "--sensor-id", "imu0",
                               "--out", out],
                              capture_output=True, text=True)
        sys.stdout.write(proc.stdout)
        sys.stderr.write(proc.stderr)
        if proc.returncode == 0:
            print("[fail] rosbag1 should be rejected, exit was 0",
                  file=sys.stderr)
            return 1
        msg = proc.stderr.lower() + proc.stdout.lower()
        if "rosbag1" not in msg or "csv" not in msg or "auto" not in msg:
            print("[fail] rosbag1 error message missing supported list "
                  "(got: %r)" % (proc.stderr,), file=sys.stderr)
            return 1
        # The unsupported-format error should map to user-error (1), not
        # any of the other exit codes.
        if proc.returncode != 1:
            print("[fail] rosbag1 should exit 1 (user error), got %d" %
                  proc.returncode, file=sys.stderr)
            return 1

    print("[pass] e2e_inspect_dataset_imu_formats")
    return 0


if __name__ == "__main__":
    sys.exit(main())
