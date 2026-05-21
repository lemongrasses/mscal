#!/usr/bin/env python3
"""E2E: mscal-cli imu-allan-debug --imu <fixture> --out <tmp>.

Verifies that the M2a debug subcommand:
  - exits 0 against a valid IMU CSV
  - produces allan_curve.csv, allan_noise_summary.yaml,
    diagnostics.yaml, artifacts.yaml in the output directory
  - allan_curve.csv has the expected columns and at least one row
  - allan_noise_summary.yaml has the canonical schema marker and
    per-axis blocks for gyro_x, gyro_y, gyro_z, accel_x, accel_y,
    accel_z plus a warnings list
  - artifacts.yaml references the new artifacts

This test does NOT check numeric parity with MATLAB; that's the job
of e2e_imu_allan_matlab_parity.
"""

import os
import subprocess
import sys
import tempfile


REQUIRED_HEADER = (
    "tau_s,cluster_size_m,effective_sample_count,"
    "gyro_x_adev_rad_per_s,gyro_y_adev_rad_per_s,gyro_z_adev_rad_per_s,"
    "accel_x_adev_m_per_s2,accel_y_adev_m_per_s2,accel_z_adev_m_per_s2"
)

NOISE_AXES = ("gyro_x", "gyro_y", "gyro_z",
              "accel_x", "accel_y", "accel_z")


def main():
    if len(sys.argv) != 3:
        print("usage: e2e_imu_allan_debug.py <mscal-cli> <fixture>",
              file=sys.stderr)
        return 2

    cli, fixture = sys.argv[1], sys.argv[2]
    if not os.access(cli, os.X_OK):
        print("[fail] not executable: " + cli, file=sys.stderr)
        return 1
    if not os.path.isfile(fixture):
        print("[fail] fixture missing: " + fixture, file=sys.stderr)
        return 1

    with tempfile.TemporaryDirectory(prefix="mscal_allan_e2e_") as out:
        proc = subprocess.run(
            [cli, "imu-allan-debug",
             "--imu", fixture,
             "--sensor-id", "imu0",
             "--out", out],
            capture_output=True, text=True)
        sys.stdout.write(proc.stdout)
        sys.stderr.write(proc.stderr)
        if proc.returncode != 0:
            print("[fail] mscal-cli exited %d" % proc.returncode,
                  file=sys.stderr)
            return 1

        curve = os.path.join(out, "allan_curve.csv")
        summary = os.path.join(out, "allan_noise_summary.yaml")
        diag = os.path.join(out, "diagnostics.yaml")
        arts = os.path.join(out, "artifacts.yaml")
        for p in (curve, summary, diag, arts):
            if not os.path.isfile(p):
                print("[fail] missing artifact: " + p, file=sys.stderr)
                return 1

        with open(curve, "r", encoding="utf-8") as f:
            curve_lines = f.read().splitlines()
        if not curve_lines or curve_lines[0] != REQUIRED_HEADER:
            print("[fail] allan_curve.csv header mismatch\n"
                  "  expected: %s\n"
                  "  got:      %s" % (REQUIRED_HEADER, curve_lines[0]
                                       if curve_lines else "(empty)"),
                  file=sys.stderr)
            return 1
        if len(curve_lines) < 2:
            print("[fail] allan_curve.csv has no data rows",
                  file=sys.stderr)
            return 1
        # Every data row should split into exactly 9 columns.
        for ln in curve_lines[1:]:
            cols = ln.split(",")
            if len(cols) != 9:
                print("[fail] allan_curve.csv row has %d cols, "
                      "expected 9: %r" % (len(cols), ln),
                      file=sys.stderr)
                return 1

        with open(summary, "r", encoding="utf-8") as f:
            sum_text = f.read()
        if "mscal.imu_allan_noise.v1" not in sum_text:
            print("[fail] allan_noise_summary.yaml missing schema marker",
                  file=sys.stderr)
            return 1
        for axis in NOISE_AXES:
            block_header = axis + ":"
            if block_header not in sum_text:
                print("[fail] allan_noise_summary.yaml missing "
                      "axis block: %s" % axis, file=sys.stderr)
                return 1
        for key in ("N_raw", "K_raw", "B_raw", "B_tau_s",
                    "fit_ok"):
            if key not in sum_text:
                print("[fail] allan_noise_summary.yaml missing key: %s"
                      % key, file=sys.stderr)
                return 1
        if "warnings:" not in sum_text:
            print("[fail] allan_noise_summary.yaml missing warnings list",
                  file=sys.stderr)
            return 1

        with open(arts, "r", encoding="utf-8") as f:
            arts_text = f.read()
        for art in ("allan_curve.csv",
                    "allan_noise_summary.yaml",
                    "diagnostics.yaml"):
            if art not in arts_text:
                print("[fail] artifacts.yaml does not reference %s" % art,
                      file=sys.stderr)
                return 1

    print("[pass] e2e_imu_allan_debug")
    return 0


if __name__ == "__main__":
    sys.exit(main())
