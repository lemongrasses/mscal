#!/usr/bin/env python3
"""E2E: mscal-cli detect-targets-debug on synthetic checkerboard BMPs."""

import os
import re
import struct
import subprocess
import sys
import tempfile


def grep(text, key):
    m = re.search(r'^\s*' + re.escape(key) + r'\s*:\s*(.+?)\s*$', text,
                  flags=re.MULTILINE)
    return m.group(1).strip() if m else None


def run_cli(cli, args):
    return subprocess.run(
        [cli, 'detect-targets-debug'] + args,
        capture_output=True, text=True)


def write_gray_bmp(path, width, height, pixel_fn):
    """Write 24-bit BGR BMP; pixel_fn(x, y) -> 0..255, y=0 top row."""
    row_stride = ((width * 3 + 3) // 4) * 4
    pixel_data_size = row_stride * height
    file_size = 14 + 40 + pixel_data_size
    with open(path, 'wb') as f:
        f.write(b'BM')
        f.write(struct.pack('<I', file_size))
        f.write(struct.pack('<HH', 0, 0))
        f.write(struct.pack('<I', 14 + 40))
        f.write(struct.pack('<I', 40))
        f.write(struct.pack('<i', width))
        f.write(struct.pack('<i', height))
        f.write(struct.pack('<HH', 1, 24))
        f.write(struct.pack('<I', 0))
        f.write(struct.pack('<I', pixel_data_size))
        f.write(struct.pack('<i', 2835))
        f.write(struct.pack('<i', 2835))
        f.write(struct.pack('<I', 0))
        f.write(struct.pack('<I', 0))
        pad = row_stride - width * 3
        for y in range(height - 1, -1, -1):
            row = bytearray()
            for x in range(width):
                v = pixel_fn(x, y) & 0xFF
                row.extend((v, v, v))
            row.extend(b'\x00' * pad)
            f.write(row)


def write_checkerboard_bmp(path, inner_rows, inner_cols,
                           square_px=48, border_px=64):
    width = border_px * 2 + (inner_cols + 1) * square_px
    height = border_px * 2 + (inner_rows + 1) * square_px

    def pixel(x, y):
        bx, by = x - border_px, y - border_px
        if bx < 0 or by < 0:
            return 255
        sc = bx // square_px
        sr = by // square_px
        if sc > inner_cols or sr > inner_rows:
            return 255
        return 0 if (sr + sc) % 2 == 0 else 255

    write_gray_bmp(path, width, height, pixel)


def write_blank_bmp(path, width=640, height=480):
    write_gray_bmp(path, width, height, lambda x, y: 255)


def base_args(img_dir, out_dir, rows=7, cols=10, square=0.04, detector=None):
    args = [
        '--images', img_dir,
        '--sensor-id', 'cam0',
        '--target', 'checkerboard',
        '--checkerboard-rows', str(rows),
        '--checkerboard-cols', str(cols),
        '--square-size', str(square),
        '--out', out_dir,
    ]
    if detector is not None:
        args.extend(['--detector', detector])
    return args


def list_out_files(out_dir):
    return sorted(
        f for f in os.listdir(out_dir)
        if os.path.isfile(os.path.join(out_dir, f))
    )


def read_summary(out_dir):
    path = os.path.join(out_dir, 'target_detection_summary.yaml')
    with open(path, 'r', encoding='utf-8') as f:
        return f.read()


def read_observations(out_dir):
    path = os.path.join(out_dir, 'target_observations.yaml')
    with open(path, 'r', encoding='utf-8') as f:
        return f.read()


def assert_expected_output_files(out_dir):
    files = list_out_files(out_dir)
    expected = sorted([
        'artifacts.yaml',
        'target_detection_summary.yaml',
        'target_observations.yaml',
    ])
    if files != expected:
        print('[fail] unexpected output files: ' + repr(files),
              file=sys.stderr)
        return False
    return True


def assert_artifacts_index(arts_text):
    for name in ('target_detection_summary.yaml', 'target_observations.yaml'):
        if name not in arts_text:
            print('[fail] artifacts missing ' + name, file=sys.stderr)
            return False
    return True


def count_observations_blocks(text):
    return len(re.findall(r'^\s*-\s*frame_index:', text, flags=re.MULTILINE))


def corner_block(text, corner_id):
    lines = text.splitlines()
    for i, line in enumerate(lines):
        if not re.match(r'\s*-\s*id:\s*' + str(corner_id) + r'\s*$', line):
            continue
        out = {}
        for j in range(i + 1, min(i + 10, len(lines))):
            if re.match(r'\s*-\s*id:\s*\d+', lines[j]):
                break
            m = re.match(r'\s+(\w+):\s*(\S+)', lines[j])
            if m:
                out[m.group(1)] = m.group(2)
        return out
    return None


def is_finite_number(s):
    try:
        v = float(s)
        return v == v and abs(v) != float('inf')
    except ValueError:
        return False


def test_success_one_board(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        proc = run_cli(cli, base_args(img, out))
        sys.stdout.write(proc.stdout)
        sys.stderr.write(proc.stderr)
        if proc.returncode != 0:
            print('[fail] A: exit %d' % proc.returncode, file=sys.stderr)
            return 1
        if not assert_expected_output_files(out):
            return 1
        text = read_summary(out)
        if 'mscal.target_detection_debug.v1' not in text:
            print('[fail] A: missing summary schema', file=sys.stderr)
            return 1
        for key, val in (
            ('frame_count', '1'),
            ('processed_frame_count', '1'),
            ('successful_frame_count', '1'),
            ('failed_frame_count', '0'),
            ('observation_count', '1'),
            ('detector_name', 'opencv_checkerboard'),
            ('target_type', 'checkerboard'),
        ):
            got = grep(text, key)
            if got != val:
                print('[fail] A: %s got %r want %s' % (key, got, val),
                      file=sys.stderr)
                return 1
        obs_text = read_observations(out)
        if 'mscal.target_observations.v1' not in obs_text:
            print('[fail] A: missing observations schema', file=sys.stderr)
            return 1
        if count_observations_blocks(obs_text) != 1:
            print('[fail] A: observations count', file=sys.stderr)
            return 1
        if grep(obs_text, 'corner_count') != '70':
            print('[fail] A: corner_count', file=sys.stderr)
            return 1
        c0 = corner_block(obs_text, 0)
        c69 = corner_block(obs_text, 69)
        if not c0 or c0.get('row') != '0' or c0.get('col') != '0':
            print('[fail] A: corner 0 row/col', file=sys.stderr)
            return 1
        if not c69 or c69.get('row') != '6' or c69.get('col') != '9':
            print('[fail] A: corner 69 row/col', file=sys.stderr)
            return 1
        for c in (c0, c69):
            if c.get('object_z') != '0':
                print('[fail] A: object_z', file=sys.stderr)
                return 1
            if not is_finite_number(c.get('image_x', '')) or not is_finite_number(c.get('image_y', '')):
                print('[fail] A: image coords', file=sys.stderr)
                return 1
        if float(c0.get('object_x', '-1')) != 0.0 or float(c0.get('object_y', '-1')) != 0.0:
            print('[fail] A: corner 0 object point', file=sys.stderr)
            return 1
        if abs(float(c69.get('object_x')) - 9 * 0.04) > 1e-9 or abs(float(c69.get('object_y')) - 6 * 0.04) > 1e-9:
            print('[fail] A: corner 69 object point', file=sys.stderr)
            return 1
        arts = open(os.path.join(out, 'artifacts.yaml'), encoding='utf-8').read()
        if not assert_artifacts_index(arts):
            return 1
    print('[ok] A success one checkerboard')
    return 0


def test_mixed(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        write_blank_bmp(os.path.join(img, 'blank.bmp'))
        proc = run_cli(cli, base_args(img, out))
        if proc.returncode != 0:
            print('[fail] B: exit %d' % proc.returncode, file=sys.stderr)
            sys.stderr.write(proc.stderr)
            return 1
        text = read_summary(out)
        if grep(text, 'frame_count') != '2':
            print('[fail] B: frame_count', file=sys.stderr)
            return 1
        if grep(text, 'successful_frame_count') != '1':
            print('[fail] B: successful_frame_count', file=sys.stderr)
            return 1
        if grep(text, 'failed_frame_count') != '1':
            print('[fail] B: failed_frame_count', file=sys.stderr)
            return 1
        if 'failed_frames' not in text or 'blank.bmp' not in text:
            print('[fail] B: failed_frames', file=sys.stderr)
            return 1
        obs_text = read_observations(out)
        if count_observations_blocks(obs_text) != 1:
            print('[fail] B: observations count', file=sys.stderr)
            return 1
        if not assert_expected_output_files(out):
            return 1
        arts = open(os.path.join(out, 'artifacts.yaml'), encoding='utf-8').read()
        if not assert_artifacts_index(arts):
            return 1
    print('[ok] B mixed success and failure')
    return 0


def test_all_fail(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_blank_bmp(os.path.join(img, 'blank.bmp'))
        proc = run_cli(cli, base_args(img, out))
        if proc.returncode != 3:
            print('[fail] C: expected exit 3, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
        if not os.path.isfile(os.path.join(out, 'target_detection_summary.yaml')):
            print('[fail] C: summary missing', file=sys.stderr)
            return 1
        text = read_summary(out)
        if grep(text, 'failed_frame_count') != grep(text, 'frame_count'):
            print('[fail] C: failed_frame_count', file=sys.stderr)
            return 1
        obs_text = read_observations(out)
        if count_observations_blocks(obs_text) != 0:
            print('[fail] C: observations should be empty', file=sys.stderr)
            return 1
        if re.search(r'^\s*observations:\s*\[\s*\]\s*$', obs_text, re.MULTILINE) is None and \
           'observations: []' not in obs_text.replace(' ', ''):
            print('[fail] C: observations list not empty', file=sys.stderr)
            return 1
        if not assert_expected_output_files(out):
            return 1
        arts = open(os.path.join(out, 'artifacts.yaml'), encoding='utf-8').read()
        if not assert_artifacts_index(arts):
            return 1
    print('[ok] C all frames fail exit 3')
    return 0


def test_unsupported_detector(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        proc = run_cli(cli, base_args(img, out, detector='does_not_exist'))
        if proc.returncode != 1:
            print('[fail] D: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] D unsupported detector')
    return 0


def test_unsupported_target(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        args = base_args(img, out)
        args[args.index('checkerboard')] = 'aprilgrid'
        proc = run_cli(cli, args)
        if proc.returncode != 1:
            print('[fail] E: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] E unsupported target')
    return 0


def test_invalid_config(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        proc = run_cli(cli, base_args(img, out, rows=0, cols=10))
        if proc.returncode != 1:
            print('[fail] F: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] F invalid checkerboard config')
    return 0


def test_empty_folder(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        proc = run_cli(cli, base_args(img, out) + ['--image-format', 'image_folder'])
        if proc.returncode != 2:
            print('[fail] G: expected exit 2, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] G empty image folder')
    return 0


def test_artifacts_round_trip(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        proc = run_cli(cli, base_args(img, out))
        if proc.returncode != 0:
            print('[fail] I: exit %d' % proc.returncode, file=sys.stderr)
            return 1
        if not assert_expected_output_files(out):
            return 1
        arts_path = os.path.join(out, 'artifacts.yaml')
        with open(arts_path, encoding='utf-8') as f:
            arts = f.read()
        for rel in ('target_detection_summary.yaml', 'target_observations.yaml'):
            if rel not in arts:
                print('[fail] I: missing artifact entry ' + rel, file=sys.stderr)
                return 1
            if not os.path.isfile(os.path.join(out, rel)):
                print('[fail] I: missing file ' + rel, file=sys.stderr)
                return 1
    print('[ok] I artifacts round-trip')
    return 0


def test_auto_format(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        args = base_args(img, out) + ['--image-format', 'auto']
        proc = run_cli(cli, args)
        if proc.returncode != 0:
            print('[fail] H: exit %d' % proc.returncode, file=sys.stderr)
            sys.stderr.write(proc.stderr)
            return 1
        text = read_summary(out)
        if grep(text, 'image_format') != 'image_folder':
            print('[fail] H: image_format', file=sys.stderr)
            return 1
    print('[ok] H auto image format')
    return 0


def test_robust_profile(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        args = base_args(img, out) + ['--checkerboard-profile', 'robust']
        proc = run_cli(cli, args)
        if proc.returncode != 0:
            print('[fail] J: exit %d' % proc.returncode, file=sys.stderr)
            sys.stderr.write(proc.stderr)
            return 1
        text = read_summary(out)
        if grep(text, 'successful_frame_count') != '1':
            print('[fail] J: successful_frame_count', file=sys.stderr)
            return 1
    print('[ok] J robust checkerboard profile')
    return 0


def main():
    if len(sys.argv) != 2:
        print('usage: e2e_detect_targets_debug.py <mscal-cli>', file=sys.stderr)
        return 2
    cli = sys.argv[1]
    if not os.access(cli, os.X_OK):
        print('[fail] not executable: ' + cli, file=sys.stderr)
        return 1

    rc = 0
    for fn in (
        test_success_one_board,
        test_mixed,
        test_all_fail,
        test_unsupported_detector,
        test_unsupported_target,
        test_invalid_config,
        test_empty_folder,
        test_artifacts_round_trip,
        test_auto_format,
        test_robust_profile,
    ):
        rc |= fn(cli)
    return rc


if __name__ == '__main__':
    sys.exit(main())
