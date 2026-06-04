#!/usr/bin/env python3
"""E2E: inspect-dataset with euroc_camera adapter (M5ak)."""

import os
import re
import subprocess
import sys
import tempfile


REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
FIXTURE_CAM0 = os.path.join(
    REPO, "tests", "fixtures", "euroc", "euroc_camera_minimal", "mav0", "cam0"
)


def grep(text, key):
    m = re.search(r'^\s*' + re.escape(key) + r'\s*:\s*(.+?)\s*$', text,
                  flags=re.MULTILINE)
    return m.group(1) if m else None


def grep_bool(text, key):
    v = grep(text, key)
    if v is None:
        return None
    return v.lower() in ('true', 'yes', '1')


def grep_float(text, key):
    v = grep(text, key)
    if v is None:
        return None
    try:
        return float(v)
    except ValueError:
        return None


def run_inspect(cli, img_path, image_format, out_dir):
    return subprocess.run(
        [cli, 'inspect-dataset',
         '--images', img_path,
         '--image-format', image_format,
         '--sensor-id', 'cam0',
         '--out', out_dir],
        capture_output=True,
        text=True,
    )


def check_success_outputs(out_dir):
    diag_path = os.path.join(out_dir, 'diagnostics.yaml')
    if not os.path.isfile(diag_path):
        print('[fail] missing diagnostics.yaml', file=sys.stderr)
        return False
    with open(diag_path, encoding='utf-8') as f:
        text = f.read()
    if grep(text, 'frame_count') != '3':
        print('[fail] frame_count expected 3, got %r' % grep(text, 'frame_count'),
              file=sys.stderr)
        return False
    if grep_bool(text, 'timestamps_provided') is not True:
        print('[fail] timestamps_provided', file=sys.stderr)
        return False
    if grep_bool(text, 'timestamps_placeholder') is not False:
        print('[fail] timestamps_placeholder', file=sys.stderr)
        return False
    if grep(text, 'detected_format') != 'euroc_camera':
        print('[fail] detected_format', file=sys.stderr)
        return False
    if 'timestamps_are_placeholder' in text:
        print('[fail] placeholder warning present', file=sys.stderr)
        return False
    median_dt = grep_float(text, 'median_dt_s')
    sample_hz = grep_float(text, 'sample_rate_hz')
    if not median_dt or median_dt <= 0:
        print('[fail] median_dt_s', file=sys.stderr)
        return False
    if not sample_hz or sample_hz <= 0:
        print('[fail] sample_rate_hz', file=sys.stderr)
        return False
    return True


def main():
    if len(sys.argv) < 2:
        print('usage: e2e_inspect_dataset_euroc_camera.py <mscal-cli>', file=sys.stderr)
        return 2
    cli = sys.argv[1]
    if not os.path.isdir(FIXTURE_CAM0):
        print('[fail] missing fixture: ' + FIXTURE_CAM0, file=sys.stderr)
        return 1

    with tempfile.TemporaryDirectory(prefix='mscal_euroc_e2e_') as out:
        proc = run_inspect(cli, FIXTURE_CAM0, 'euroc_camera', out)
        sys.stdout.write(proc.stdout)
        sys.stderr.write(proc.stderr)
        if proc.returncode != 0:
            print('[fail] explicit euroc_camera exit %d' % proc.returncode,
                  file=sys.stderr)
            return 1
        if not check_success_outputs(out):
            return 1

    with tempfile.TemporaryDirectory(prefix='mscal_euroc_auto_') as out:
        proc = run_inspect(cli, FIXTURE_CAM0, 'auto', out)
        sys.stdout.write(proc.stdout)
        sys.stderr.write(proc.stderr)
        if proc.returncode != 0:
            print('[fail] auto format exit %d' % proc.returncode, file=sys.stderr)
            return 1
        if not check_success_outputs(out):
            return 1

    # Missing image: temp copy without png on disk
    with tempfile.TemporaryDirectory(prefix='mscal_euroc_bad_') as tmp:
        cam = os.path.join(tmp, 'cam0')
        data = os.path.join(cam, 'data')
        os.makedirs(data)
        with open(os.path.join(cam, 'data.csv'), 'w', encoding='utf-8') as f:
            f.write('#timestamp [ns],filename\n')
            f.write('1000,gone.png\n')
        out_bad = os.path.join(tmp, 'out')
        os.makedirs(out_bad, exist_ok=True)
        proc = run_inspect(cli, cam, 'euroc_camera', out_bad)
        if proc.returncode == 0:
            print('[fail] missing image should fail', file=sys.stderr)
            return 1

    print('[pass] e2e_inspect_dataset_euroc_camera')
    return 0


if __name__ == '__main__':
    sys.exit(main())
