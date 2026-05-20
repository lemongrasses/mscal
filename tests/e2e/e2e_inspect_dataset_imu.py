#!/usr/bin/env python3
"""E2E: mscal-cli inspect-dataset --imu <fixture> --out <tmp>.

Verifies:
  - command exits 0
  - diagnostics.yaml exists and contains the expected scalar fields
  - artifacts.yaml exists and references diagnostics.yaml

Driven by CTest from tests/CMakeLists.txt. Uses only the Python 3
standard library so it runs on any platform CTest itself runs on.
"""

import os
import re
import subprocess
import sys
import tempfile


def grep(text, key):
    """Return the first scalar value following 'key:' as a string, or None."""
    m = re.search(r'^\s*' + re.escape(key) + r'\s*:\s*(.+?)\s*$', text,
                  flags=re.MULTILINE)
    return m.group(1) if m else None


def main():
    if len(sys.argv) != 3:
        print("usage: e2e_inspect_dataset_imu.py <mscal-cli> <fixture>",
              file=sys.stderr)
        return 2

    cli, fixture = sys.argv[1], sys.argv[2]
    if not os.access(cli, os.X_OK):
        print("[fail] not executable: " + cli, file=sys.stderr)
        return 1
    if not os.path.isfile(fixture):
        print("[fail] fixture missing: " + fixture, file=sys.stderr)
        return 1

    with tempfile.TemporaryDirectory(prefix="mscal_e2e_") as out:
        proc = subprocess.run(
            [cli, "inspect-dataset",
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

        diag = os.path.join(out, "diagnostics.yaml")
        arts = os.path.join(out, "artifacts.yaml")
        for p in (diag, arts):
            if not os.path.isfile(p):
                print("[fail] missing artifact: " + p, file=sys.stderr)
                return 1

        with open(diag, "r", encoding="utf-8") as f:
            diag_text = f.read()
        with open(arts, "r", encoding="utf-8") as f:
            arts_text = f.read()

        # Schema correctness.
        if "mscal.diagnostics.v1" not in diag_text:
            print("[fail] diagnostics.yaml missing schema marker",
                  file=sys.stderr)
            return 1
        if "mscal.artifacts.v1" not in arts_text:
            print("[fail] artifacts.yaml missing schema marker",
                  file=sys.stderr)
            return 1

        # Numeric fields.
        sample_count = grep(diag_text, "sample_count")
        sample_rate  = grep(diag_text, "sample_rate_hz")
        median_dt    = grep(diag_text, "median_dt_s")
        timestamp_monotonic = grep(diag_text, "timestamp_monotonic")
        if sample_count is None:
            print("[fail] diagnostics.yaml: missing sample_count",
                  file=sys.stderr)
            return 1
        try:
            n = int(sample_count)
        except ValueError:
            print("[fail] sample_count not int: " + sample_count,
                  file=sys.stderr)
            return 1
        if n != 10:
            print("[fail] expected 10 samples in fixture, got %d" % n,
                  file=sys.stderr)
            return 1

        # Either sample_rate or median_dt should be sensible.
        ok_timing = False
        if median_dt is not None:
            try:
                if abs(float(median_dt) - 0.005) < 1e-6:
                    ok_timing = True
            except ValueError:
                pass
        if (not ok_timing) and sample_rate is not None:
            try:
                if abs(float(sample_rate) - 200.0) < 1e-3:
                    ok_timing = True
            except ValueError:
                pass
        if not ok_timing:
            print("[fail] diagnostics.yaml: timing fields not sensible "
                  "(median_dt_s=%r sample_rate_hz=%r)" %
                  (median_dt, sample_rate), file=sys.stderr)
            return 1

        if timestamp_monotonic is None or \
                timestamp_monotonic.lower() not in ("true", "yes"):
            print("[fail] diagnostics.yaml: timestamp_monotonic not true "
                  "(got %r)" % timestamp_monotonic, file=sys.stderr)
            return 1

        # artifacts.yaml references diagnostics.
        if "diagnostics.yaml" not in arts_text:
            print("[fail] artifacts.yaml does not reference diagnostics.yaml",
                  file=sys.stderr)
            return 1

    print("[pass] e2e_inspect_dataset_imu")
    return 0


if __name__ == "__main__":
    sys.exit(main())
