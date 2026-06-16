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


def test_aprilgrid_target_without_flags(cli):
    # --target aprilgrid with only checkerboard flags. If the AprilGrid backend
    # is built, this fails as a user error (missing aprilgrid flags, exit 1);
    # if not built, it fails as backend-unavailable (exit 4). Both are accepted.
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        args = base_args(img, out)
        args[args.index('checkerboard')] = 'aprilgrid'
        proc = run_cli(cli, args)
        if proc.returncode not in (1, 4):
            print('[fail] E: expected exit 1 or 4, got %d' % proc.returncode,
                  file=sys.stderr)
            sys.stderr.write(proc.stderr)
            return 1
    print('[ok] E aprilgrid target without flags rejected')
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


def aprilgrid_args(img_dir, out_dir, rows=3, cols=3, size=0.088, spacing=0.3,
                   family='tag36h11', detector='apriltag_aprilgrid'):
    args = [
        '--images', img_dir,
        '--image-format', 'image_folder',
        '--sensor-id', 'cam0',
        '--target', 'aprilgrid',
        '--aprilgrid-tag-rows', str(rows),
        '--aprilgrid-tag-cols', str(cols),
        '--aprilgrid-tag-size', str(size),
        '--aprilgrid-tag-spacing', str(spacing),
        '--aprilgrid-family', family,
        '--out', out_dir,
    ]
    if detector is not None:
        args.extend(['--detector', detector])
    return args


def target_config_path(fixture_dir):
    # fixture_dir is tests/fixtures/images/aprilgrid_synthetic; the target
    # config fixture lives at tests/fixtures/target_configs/aprilgrid_3x3.yaml.
    return os.path.normpath(
        os.path.join(fixture_dir, '..', '..', 'target_configs',
                     'aprilgrid_3x3.yaml'))


def checkerboard_config_path(fixture_dir):
    # Same root as target_config_path; points to checkerboard_7x10.yaml.
    return os.path.normpath(
        os.path.join(fixture_dir, '..', '..', 'target_configs',
                     'checkerboard_7x10.yaml'))


def test_aprilgrid_target_config(cli, fixture_dir):
    cfg = target_config_path(fixture_dir)
    if not os.path.exists(cfg):
        print('[fail] N: missing fixture %s' % cfg, file=sys.stderr)
        return 1
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        proc = run_cli(cli, [
            '--images', fixture_dir, '--image-format', 'image_folder',
            '--sensor-id', 'cam0', '--target-config', cfg, '--out', out,
        ])
        if proc.returncode == 4:
            # no-aprilgrid build: parser ran, backend unavailable is acceptable.
            if 'MSCAL_WITH_APRILGRID' not in proc.stderr:
                print('[fail] N: backend-unavailable message missing',
                      file=sys.stderr)
                return 1
            print('[ok] N aprilgrid target-config (backend unavailable)')
            return 0
        if proc.returncode != 0:
            print('[fail] N: exit %d' % proc.returncode, file=sys.stderr)
            sys.stderr.write(proc.stderr)
            return 1
        if not assert_expected_output_files(out):
            return 1
        summary = read_summary(out)
        for key, val in (
            ('target_type', 'aprilgrid'),
            ('aprilgrid_tag_rows', '3'),
            ('aprilgrid_tag_cols', '3'),
            ('aprilgrid_tag_family', 'tag36h11'),
        ):
            got = grep(summary, key)
            if got != val:
                print('[fail] N: %s got %r want %s' % (key, got, val),
                      file=sys.stderr)
                return 1
        if int(grep(summary, 'successful_frame_count')) < 1:
            print('[fail] N: no successful frames', file=sys.stderr)
            return 1
        obs = read_observations(out)
        if 'target_type: aprilgrid' not in obs:
            print('[fail] N: observations target_type', file=sys.stderr)
            return 1
    print('[ok] N aprilgrid target-config')
    return 0


def test_target_config_mismatch(cli, fixture_dir):
    # --target checkerboard with an aprilgrid target-config must fail (exit 1).
    cfg = target_config_path(fixture_dir)
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        proc = run_cli(cli, [
            '--images', fixture_dir, '--image-format', 'image_folder',
            '--sensor-id', 'cam0', '--target', 'checkerboard',
            '--target-config', cfg, '--out', out,
        ])
        if proc.returncode != 1:
            print('[fail] O: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] O target-config / --target mismatch rejected')
    return 0


def test_target_config_mixing_rejected(cli, fixture_dir):
    # --target-config combined with a manual geometry flag must fail (exit 1).
    cfg = target_config_path(fixture_dir)
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        proc = run_cli(cli, [
            '--images', fixture_dir, '--image-format', 'image_folder',
            '--sensor-id', 'cam0', '--target-config', cfg,
            '--aprilgrid-tag-rows', '6', '--out', out,
        ])
        if proc.returncode != 1:
            print('[fail] P: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] P target-config + manual flag mixing rejected')
    return 0


def test_target_config_missing_file(cli, fixture_dir):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        proc = run_cli(cli, [
            '--images', fixture_dir, '--image-format', 'image_folder',
            '--sensor-id', 'cam0', '--target-config',
            os.path.join(out, 'does_not_exist.yaml'), '--out', out,
        ])
        if proc.returncode != 2:
            print('[fail] Q: expected exit 2 (IoError/DatasetError), got %d'
                  % proc.returncode, file=sys.stderr)
            return 1
    print('[ok] Q missing target-config file rejected (exit 2)')
    return 0


def test_target_config_invalid(cli, fixture_dir):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        bad = os.path.join(out, 'bad.yaml')
        with open(bad, 'w', encoding='utf-8') as f:
            f.write("target_type: 'aprilgrid'\ntagRows: 6\n")  # missing fields
        proc = run_cli(cli, [
            '--images', fixture_dir, '--image-format', 'image_folder',
            '--sensor-id', 'cam0', '--target-config', bad, '--out', out,
        ])
        if proc.returncode != 1:
            print('[fail] R: expected exit 1 (user error), got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] R invalid target-config rejected')
    return 0


def test_target_config_unsupported_type(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        with tempfile.NamedTemporaryFile(suffix='.yaml', mode='w',
                                         delete=False) as f:
            f.write("target_type: 'aruco'\n")
            tmp = f.name
        try:
            proc = run_cli(cli, [
                '--images', img, '--sensor-id', 'cam0',
                '--target-config', tmp, '--out', out,
            ])
            if proc.returncode != 1:
                print('[fail] U: expected exit 1 (user error), got %d'
                      % proc.returncode, file=sys.stderr)
                sys.stderr.write(proc.stderr)
                return 1
        finally:
            os.unlink(tmp)
    print('[ok] U unsupported target type in --target-config rejected')
    return 0


def test_checkerboard_target_config(cli, fixture_dir):
    cfg = checkerboard_config_path(fixture_dir)
    if not os.path.exists(cfg):
        print('[fail] S: missing fixture %s' % cfg, file=sys.stderr)
        return 1
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        proc = run_cli(cli, [
            '--images', img,
            '--sensor-id', 'cam0',
            '--target-config', cfg,
            '--out', out,
        ])
        sys.stdout.write(proc.stdout)
        sys.stderr.write(proc.stderr)
        if proc.returncode != 0:
            print('[fail] S: exit %d' % proc.returncode, file=sys.stderr)
            return 1
        if not assert_expected_output_files(out):
            return 1
        summary = read_summary(out)
        for key, val in (
            ('target_type', 'checkerboard'),
            ('detector_name', 'opencv_checkerboard'),
            ('checkerboard_rows', '7'),
            ('checkerboard_cols', '10'),
            ('frame_count', '1'),
            ('successful_frame_count', '1'),
        ):
            got = grep(summary, key)
            if got != val:
                print('[fail] S: %s got %r want %s' % (key, got, val),
                      file=sys.stderr)
                return 1
        sq = grep(summary, 'square_size')
        try:
            if abs(float(sq) - 0.04) > 1e-9:
                print('[fail] S: square_size got %r want ~0.04' % sq,
                      file=sys.stderr)
                return 1
        except (TypeError, ValueError):
            print('[fail] S: square_size not parseable: %r' % sq,
                  file=sys.stderr)
            return 1
        obs = read_observations(out)
        if 'mscal.target_observations.v1' not in obs:
            print('[fail] S: missing observations schema', file=sys.stderr)
            return 1
        if count_observations_blocks(obs) != 1:
            print('[fail] S: expected 1 observation block', file=sys.stderr)
            return 1
    print('[ok] S checkerboard target-config')
    return 0


def test_checkerboard_target_config_type_mismatch(cli, fixture_dir):
    # --target aprilgrid with a checkerboard target-config must fail (exit 1).
    cfg = checkerboard_config_path(fixture_dir)
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        proc = run_cli(cli, [
            '--images', img,
            '--sensor-id', 'cam0',
            '--target', 'aprilgrid',
            '--target-config', cfg,
            '--out', out,
        ])
        if proc.returncode != 1:
            print('[fail] T: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            sys.stderr.write(proc.stderr)
            return 1
    print('[ok] T checkerboard target-config / --target aprilgrid mismatch rejected')
    return 0


def test_aprilgrid_detection(cli, fixture_dir):
    # Backend may be compiled out (no-aprilgrid preset). In that case exit 4 +
    # a clear message is expected; otherwise detection must succeed.
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        proc = run_cli(cli, aprilgrid_args(fixture_dir, out))
        if proc.returncode == 4:
            if 'MSCAL_WITH_APRILGRID' not in proc.stderr:
                print('[fail] K: backend-unavailable message missing',
                      file=sys.stderr)
                sys.stderr.write(proc.stderr)
                return 1
            print('[ok] K aprilgrid backend unavailable (clean error)')
            return 0
        if proc.returncode != 0:
            print('[fail] K: exit %d' % proc.returncode, file=sys.stderr)
            sys.stderr.write(proc.stderr)
            return 1
        if not assert_expected_output_files(out):
            return 1
        summary = read_summary(out)
        for key, val in (
            ('detector_name', 'apriltag_aprilgrid'),
            ('target_type', 'aprilgrid'),
            ('aprilgrid_tag_rows', '3'),
            ('aprilgrid_tag_cols', '3'),
            ('aprilgrid_tag_family', 'tag36h11'),
        ):
            got = grep(summary, key)
            if got != val:
                print('[fail] K: %s got %r want %s' % (key, got, val),
                      file=sys.stderr)
                return 1
        if int(grep(summary, 'successful_frame_count')) < 1:
            print('[fail] K: no successful frames', file=sys.stderr)
            return 1

        obs = read_observations(out)
        if 'mscal.target_observations.v1' not in obs:
            print('[fail] K: missing observations schema', file=sys.stderr)
            return 1
        if 'target_type: aprilgrid' not in obs:
            print('[fail] K: observations target_type', file=sys.stderr)
            return 1
        for field in ('aprilgrid_tag_family', 'aprilgrid_tag_rows',
                      'aprilgrid_tag_cols', 'aprilgrid_tag_size_m',
                      'aprilgrid_tag_spacing'):
            if field not in obs:
                print('[fail] K: target_config missing ' + field,
                      file=sys.stderr)
                return 1
        if count_observations_blocks(obs) < 1:
            print('[fail] K: no observation blocks', file=sys.stderr)
            return 1
        # Global corner ids: tag 0 -> ids 0..3 present.
        for cid in (0, 1, 2, 3):
            c = corner_block(obs, cid)
            if not c or not is_finite_number(c.get('image_x', '')) or \
               not is_finite_number(c.get('image_y', '')):
                print('[fail] K: corner %d image coords' % cid, file=sys.stderr)
                return 1
        arts = open(os.path.join(out, 'artifacts.yaml'), encoding='utf-8').read()
        if not assert_artifacts_index(arts):
            return 1
    print('[ok] K aprilgrid detection')
    return 0


def parse_views(obs_text):
    """Split observations YAML into per-view dicts of {corner_id: (x, y)}."""
    views = []
    current = None
    for line in obs_text.splitlines():
        if re.match(r'\s*-\s*frame_index:', line):
            current = {}
            views.append(current)
            continue
        if current is None:
            continue
        m = re.match(r'\s*-\s*id:\s*(\d+)\s*$', line)
        if m:
            current['_pending'] = int(m.group(1))
            continue
        mx = re.match(r'\s+image_x:\s*(\S+)', line)
        if mx and '_pending' in current:
            current.setdefault('_x', {})[current['_pending']] = float(mx.group(1))
            continue
        my = re.match(r'\s+image_y:\s*(\S+)', line)
        if my and '_pending' in current:
            current.setdefault('_y', {})[current['_pending']] = float(my.group(1))
    out = []
    for v in views:
        xs, ys = v.get('_x', {}), v.get('_y', {})
        out.append({cid: (xs[cid], ys[cid]) for cid in xs if cid in ys})
    return out


def test_aprilgrid_rotation_invariance(cli, fixture_dir):
    """M5av: rotated synthetic AprilGrid views (rot0/90/180/270) must each
    detect the full grid, with no duplicate corner ids per view and the same
    tag-id set across all rotations (tag-local corner ordering)."""
    png_count = len([f for f in os.listdir(fixture_dir)
                     if f.lower().endswith('.png')])
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        proc = run_cli(cli, aprilgrid_args(fixture_dir, out))
        if proc.returncode == 4:
            print('[ok] M aprilgrid rotation (backend unavailable)')
            return 0
        if proc.returncode != 0:
            print('[fail] M: exit %d' % proc.returncode, file=sys.stderr)
            sys.stderr.write(proc.stderr)
            return 1
        if not assert_expected_output_files(out):
            return 1
        summary = read_summary(out)
        succ = int(grep(summary, 'successful_frame_count'))
        # Every rotated image is a fully-detectable grid.
        if succ != png_count:
            print('[fail] M: successful_frame_count %d != png_count %d'
                  % (succ, png_count), file=sys.stderr)
            return 1

        obs = read_observations(out)
        if 'target_type: aprilgrid' not in obs:
            print('[fail] M: observations target_type', file=sys.stderr)
            return 1
        views = parse_views(obs)
        if len(views) != png_count:
            print('[fail] M: parsed %d views, want %d'
                  % (len(views), png_count), file=sys.stderr)
            return 1

        tag_id_sets = []
        for vi, view in enumerate(views):
            ids = list(view.keys())
            if not ids:
                print('[fail] M: empty view %d' % vi, file=sys.stderr)
                return 1
            if len(ids) != len(set(ids)):
                print('[fail] M: duplicate corner ids in view %d' % vi,
                      file=sys.stderr)
                return 1
            # 3x3 grid -> valid global ids 0..35.
            if any(cid < 0 or cid >= 36 for cid in ids):
                print('[fail] M: out-of-range corner id in view %d' % vi,
                      file=sys.stderr)
                return 1
            tag_id_sets.append(frozenset(cid // 4 for cid in ids))

        # Same tag-id set must appear in every rotated view.
        if len(set(tag_id_sets)) != 1:
            print('[fail] M: tag-id set differs across rotations: %r'
                  % (tag_id_sets,), file=sys.stderr)
            return 1
    print('[ok] M aprilgrid rotation invariance')
    return 0


def test_aprilgrid_detector_target_mismatch(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_dbg_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_dbg_out_') as out:
        write_checkerboard_bmp(os.path.join(img, 'board.bmp'), 7, 10)
        args = base_args(img, out, detector='apriltag_aprilgrid')
        proc = run_cli(cli, args)
        if proc.returncode != 1:
            print('[fail] L: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] L apriltag detector with checkerboard target rejected')
    return 0


def main():
    if len(sys.argv) < 2:
        print('usage: e2e_detect_targets_debug.py <mscal-cli> [aprilgrid_dir]',
              file=sys.stderr)
        return 2
    cli = sys.argv[1]
    aprilgrid_dir = sys.argv[2] if len(sys.argv) > 2 else None
    if not os.access(cli, os.X_OK):
        print('[fail] not executable: ' + cli, file=sys.stderr)
        return 1

    rc = 0
    for fn in (
        test_success_one_board,
        test_mixed,
        test_all_fail,
        test_unsupported_detector,
        test_aprilgrid_target_without_flags,
        test_invalid_config,
        test_empty_folder,
        test_artifacts_round_trip,
        test_auto_format,
        test_robust_profile,
        test_aprilgrid_detector_target_mismatch,
        test_target_config_unsupported_type,
    ):
        rc |= fn(cli)
    if aprilgrid_dir is not None:
        rc |= test_aprilgrid_detection(cli, aprilgrid_dir)
        rc |= test_aprilgrid_rotation_invariance(cli, aprilgrid_dir)
        rc |= test_aprilgrid_target_config(cli, aprilgrid_dir)
        rc |= test_target_config_mismatch(cli, aprilgrid_dir)
        rc |= test_target_config_mixing_rejected(cli, aprilgrid_dir)
        rc |= test_target_config_missing_file(cli, aprilgrid_dir)
        rc |= test_target_config_invalid(cli, aprilgrid_dir)
        rc |= test_checkerboard_target_config(cli, aprilgrid_dir)
        rc |= test_checkerboard_target_config_type_mismatch(cli, aprilgrid_dir)
    return rc


if __name__ == '__main__':
    sys.exit(main())
