#!/usr/bin/env python3
"""MATLAB parity test for the M2a Allan-variance backend.

Invoked by CTest as:

  e2e_imu_allan_matlab_parity.py <mscal-cli> <fixture_dir>

where `fixture_dir` is `tests/fixtures/imu_allan/`. The fixture
directory should contain two files:

  matlab_reference_input.csv         (IMU input in mscal CSV layout)
  matlab_reference_allan_curve.csv   (golden MATLAB output)

If either file is missing, the test prints

  MATLAB Allan golden output not found; parity test skipped.

and exits 0. We do NOT invent fake golden values; the parity test
exists today to pin the harness contract so that dropping a golden
file from MATLAB is the only thing needed to enable end-to-end parity.

Golden CSV columns (in order; comma-separated):

  tau_s,
  cluster_size_m,
  gyro_x_adev, gyro_y_adev, gyro_z_adev,
  accel_x_adev, accel_y_adev, accel_z_adev,
  gyro_x_N, gyro_y_N, gyro_z_N,
  gyro_x_K, gyro_y_K, gyro_z_K,
  gyro_x_B, gyro_y_B, gyro_z_B,
  accel_x_N, accel_y_N, accel_z_N,
  accel_x_K, accel_y_K, accel_z_K,
  accel_x_B, accel_y_B, accel_z_B

The per-axis noise scalars are read from the first non-empty cell of
their column. Per-tau adev tolerance is the tighter check; per-axis
N/K/B tolerance is looser to absorb the local-slope-match fit jitter.
"""

import csv
import math
import os
import re
import subprocess
import sys
import tempfile


REL_TOL_ADEV = 1.0e-3
ABS_TOL_ADEV = 1.0e-12
REL_TOL_NKB  = 5.0e-3
ABS_TOL_NKB  = 1.0e-12


def near(a, b, rel, abs_):
    if a is None or b is None:
        return False
    if math.isnan(a) and math.isnan(b):
        return True
    if not (math.isfinite(a) and math.isfinite(b)):
        return a == b
    if abs(a - b) <= abs_:
        return True
    base = max(abs(a), abs(b))
    return base > 0 and abs(a - b) / base <= rel


def read_csv_dict(path):
    rows = []
    with open(path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append(r)
    return rows


def first_non_empty(rows, key):
    for r in rows:
        v = r.get(key, "")
        if v is not None and str(v).strip():
            try:
                return float(v)
            except ValueError:
                return None
    return None


def read_scalar_from_yaml(text, axis, kind):
    """Return float for `axis.kind_raw` line in allan_noise_summary.yaml.

    `axis` is gyro_x / accel_z / ..., `kind` is N / K / B.
    """
    pattern = re.compile(
        r"^\s*" + re.escape(axis) + r"\s*:\s*$",
        flags=re.MULTILINE)
    m = pattern.search(text)
    if not m:
        return None
    block = text[m.end():]
    key_pat = re.compile(
        r"^\s*" + kind + r"_raw\s*:\s*([-+\dEe.]+)\s*$",
        flags=re.MULTILINE)
    km = key_pat.search(block)
    if not km:
        return None
    try:
        return float(km.group(1))
    except ValueError:
        return None


def main():
    if len(sys.argv) != 3:
        print("usage: e2e_imu_allan_matlab_parity.py <mscal-cli> <fixture_dir>",
              file=sys.stderr)
        return 2

    cli, fix_dir = sys.argv[1], sys.argv[2]
    input_csv  = os.path.join(fix_dir, "matlab_reference_input.csv")
    golden_csv = os.path.join(fix_dir, "matlab_reference_allan_curve.csv")
    if not os.path.isfile(input_csv) or not os.path.isfile(golden_csv):
        print("MATLAB Allan golden output not found; parity test skipped.")
        return 0

    with tempfile.TemporaryDirectory(prefix="mscal_allan_parity_") as out:
        proc = subprocess.run(
            [cli, "imu-allan-debug",
             "--imu", input_csv,
             "--sensor-id", "imu0",
             "--out", out],
            capture_output=True, text=True)
        sys.stdout.write(proc.stdout)
        sys.stderr.write(proc.stderr)
        if proc.returncode != 0:
            print("[fail] mscal-cli imu-allan-debug exited %d" %
                  proc.returncode, file=sys.stderr)
            return 1

        mscal_curve = read_csv_dict(os.path.join(out, "allan_curve.csv"))
        matlab_curve = read_csv_dict(golden_csv)
        if not mscal_curve or not matlab_curve:
            print("[fail] empty allan_curve.csv from mscal or MATLAB",
                  file=sys.stderr)
            return 1
        if len(mscal_curve) != len(matlab_curve):
            print("[fail] curve length mismatch: mscal=%d matlab=%d" %
                  (len(mscal_curve), len(matlab_curve)), file=sys.stderr)
            return 1

        # ---- Per-tau ADEV parity --------------------------------------------
        adev_keys = [
            ("gyro_x_adev",  "gyro_x_adev_rad_per_s"),
            ("gyro_y_adev",  "gyro_y_adev_rad_per_s"),
            ("gyro_z_adev",  "gyro_z_adev_rad_per_s"),
            ("accel_x_adev", "accel_x_adev_m_per_s2"),
            ("accel_y_adev", "accel_y_adev_m_per_s2"),
            ("accel_z_adev", "accel_z_adev_m_per_s2"),
        ]
        max_rel_err = 0.0
        max_abs_adev = 0.0
        for i, (m_row, c_row) in enumerate(zip(matlab_curve, mscal_curve)):
            try:
                m_m = int(float(m_row["cluster_size_m"]))
                c_m = int(float(c_row["cluster_size_m"]))
            except (KeyError, ValueError):
                print("[fail] missing cluster_size_m @ row %d" % i,
                      file=sys.stderr)
                return 1
            if m_m != c_m:
                print("[fail] row %d cluster_size_m: mscal=%d matlab=%d" %
                      (i, c_m, m_m), file=sys.stderr)
                return 1
            for matlab_key, mscal_key in adev_keys:
                try:
                    m = float(m_row[matlab_key])
                    c = float(c_row[mscal_key])
                except (KeyError, ValueError):
                    print("[fail] missing/non-numeric %s @ row %d" %
                          (matlab_key, i), file=sys.stderr)
                    return 1
                if not near(m, c, REL_TOL_ADEV, ABS_TOL_ADEV):
                    print("[fail] row %d %s (m=%d): mscal=%g matlab=%g" %
                          (i, mscal_key, m_m, c, m), file=sys.stderr)
                    return 1
                if math.isfinite(m) and math.isfinite(c):
                    max_abs_adev = max(max_abs_adev, abs(m - c))
                    base = max(abs(m), abs(c))
                    if base > 0:
                        rel = abs(m - c) / base
                        if rel > max_rel_err:
                            max_rel_err = rel

        # ---- Per-axis N / K / B parity --------------------------------------
        with open(os.path.join(out, "allan_noise_summary.yaml"),
                  "r", encoding="utf-8") as f:
            sum_text = f.read()
        axes = ("gyro_x", "gyro_y", "gyro_z",
                "accel_x", "accel_y", "accel_z")
        max_rel_nkb = 0.0
        max_abs_nkb = 0.0
        for axis in axes:
            for kind in ("N", "K", "B"):
                golden_col = axis + "_" + kind
                golden_val = first_non_empty(matlab_curve, golden_col)
                if golden_val is None:
                    continue
                mscal_val = read_scalar_from_yaml(sum_text, axis, kind)
                if mscal_val is None:
                    print("[fail] mscal allan_noise_summary missing "
                          "%s.%s" % (axis, kind), file=sys.stderr)
                    return 1
                if not near(mscal_val, golden_val,
                            REL_TOL_NKB, ABS_TOL_NKB):
                    print("[fail] %s_%s: mscal=%g matlab=%g" %
                          (axis, kind, mscal_val, golden_val),
                          file=sys.stderr)
                    return 1
                if math.isfinite(mscal_val) and math.isfinite(golden_val):
                    max_abs_nkb = max(max_abs_nkb,
                                      abs(mscal_val - golden_val))
                    base = max(abs(mscal_val), abs(golden_val))
                    if base > 0:
                        rel = abs(mscal_val - golden_val) / base
                        if rel > max_rel_nkb:
                            max_rel_nkb = rel

        print("[pass] e2e_imu_allan_matlab_parity "
              "(max adev rel err = %g, max adev abs err = %g, "
              "max N/K/B rel err = %g, max N/K/B abs err = %g)" %
              (max_rel_err, max_abs_adev, max_rel_nkb, max_abs_nkb))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except Exception as e:
        print("[fail] parity harness crashed: %r" % (e,), file=sys.stderr)
        sys.exit(1)
