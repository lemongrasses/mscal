#!/usr/bin/env python3
"""E2E: inspect-dataset with euroc_imu adapter (M5al)."""

import os
import re
import subprocess
import sys
import tempfile


REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
FIXTURE_DIR = os.path.join(
    REPO, "tests", "fixtures", "euroc", "euroc_imu_minimal", "mav0", "imu0"
)
FIXTURE_CSV = os.path.join(FIXTURE_DIR, "data.csv")
EXPECTED_SAMPLES = 10


def grep(text, key):
    m = re.search(r'^\s*' + re.escape(key) + r'\s*:\s*(.+?)\s*$', text,
                  flags=re.MULTILINE)
    return m.group(1) if m else None


def grep_bool(text, key):
    v = grep(text, key)
    if v is None:
        return None
    return v.lower() in ('true', 'yes', '1')


def run_inspect(cli, imu_path, imu_format, out_dir):
    return subprocess.run(
        [cli, 'inspect-dataset',
         '--imu', imu_path,
         '--imu-format', imu_format,
         '--sensor-id', 'imu0',
         '--out', out_dir],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        universal_newlines=True,
    )


def check_success(out_dir):
    diag_path = os.path.join(out_dir, 'diagnostics.yaml')
    if not os.path.isfile(diag_path):
        print('[fail] missing diagnostics.yaml', file=sys.stderr)
        return False
    with open(diag_path, encoding='utf-8') as f:
        text = f.read()
    if grep(text, 'sample_count') != str(EXPECTED_SAMPLES):
        print('[fail] sample_count', file=sys.stderr)
        return False
    if grep(text, 'inferred_time_unit') != 'ns':
        print('[fail] inferred_time_unit', file=sys.stderr)
        return False
    if grep_bool(text, 'timestamp_monotonic') is not True:
        print('[fail] timestamp_monotonic', file=sys.stderr)
        return False
    median_dt = grep(text, 'median_dt_s')
    sample_hz = grep(text, 'sample_rate_hz')
    if not median_dt or float(median_dt) <= 0:
        print('[fail] median_dt_s', file=sys.stderr)
        return False
    if not sample_hz or float(sample_hz) <= 0:
        print('[fail] sample_rate_hz', file=sys.stderr)
        return False
    return True


def main():
    if len(sys.argv) < 2:
        print('usage: e2e_inspect_dataset_euroc_imu.py <mscal-cli>',
              file=sys.stderr)
        return 2
    cli = sys.argv[1]
    if not os.path.isdir(FIXTURE_DIR):
        print('[fail] missing fixture dir: ' + FIXTURE_DIR, file=sys.stderr)
        return 1

    with tempfile.TemporaryDirectory(prefix='mscal_euroc_imu_dir_') as out:
        proc = run_inspect(cli, FIXTURE_DIR, 'euroc_imu', out)
        sys.stdout.write(proc.stdout)
        sys.stderr.write(proc.stderr)
        if proc.returncode != 0:
            print('[fail] directory euroc_imu exit %d' % proc.returncode,
                  file=sys.stderr)
            return 1
        if not check_success(out):
            return 1

    with tempfile.TemporaryDirectory(prefix='mscal_euroc_imu_csv_') as out:
        proc = run_inspect(cli, FIXTURE_CSV, 'euroc_imu', out)
        if proc.returncode != 0:
            print('[fail] csv file euroc_imu exit %d' % proc.returncode,
                  file=sys.stderr)
            return 1
        if not check_success(out):
            return 1

    with tempfile.TemporaryDirectory(prefix='mscal_euroc_imu_auto_') as out:
        proc = run_inspect(cli, FIXTURE_DIR, 'auto', out)
        if proc.returncode != 0:
            print('[fail] auto exit %d' % proc.returncode, file=sys.stderr)
            return 1
        if not check_success(out):
            return 1

    with tempfile.TemporaryDirectory(prefix='mscal_euroc_imu_bad_') as tmp:
        bad = os.path.join(tmp, 'imu0')
        os.makedirs(bad)
        with open(os.path.join(bad, 'data.csv'), 'w', encoding='utf-8') as f:
            f.write('#timestamp [ns],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],'
                    'a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n')
            f.write('1000,0,0,0,0,0\n')
        out_bad = os.path.join(tmp, 'out')
        os.makedirs(out_bad)
        proc = run_inspect(cli, bad, 'euroc_imu', out_bad)
        if proc.returncode == 0:
            print('[fail] missing column should fail', file=sys.stderr)
            return 1

    print('[pass] e2e_inspect_dataset_euroc_imu')
    return 0


if __name__ == '__main__':
    sys.exit(main())
