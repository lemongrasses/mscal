#!/usr/bin/env python3
"""E2E: mscal-cli inspect-dataset --images <dir> --out <tmp>.

Covers placeholder timestamps, sidecar CSV, auto format, errors, and
mutual exclusion with --imu. Uses tiny dummy image files (one byte).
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


def grep_bool(text, key):
    v = grep(text, key)
    if v is None:
        return None
    return v.lower() in ('true', 'yes', '1')


def run_cli(cli, args):
    return subprocess.run(
        [cli, 'inspect-dataset'] + args,
        capture_output=True, text=True)


def write_dummy_images(directory, names):
    for name in names:
        path = os.path.join(directory, name)
        with open(path, 'wb') as f:
            f.write(b'x')


def list_out_files(out_dir):
    return sorted(
        f for f in os.listdir(out_dir)
        if os.path.isfile(os.path.join(out_dir, f))
    )


def assert_only_diag_and_artifacts(out_dir):
    files = list_out_files(out_dir)
    if files != ['artifacts.yaml', 'diagnostics.yaml']:
        print('[fail] unexpected output files: ' + repr(files),
              file=sys.stderr)
        return False
    return True


def read_diag(out_dir):
    path = os.path.join(out_dir, 'diagnostics.yaml')
    with open(path, 'r', encoding='utf-8') as f:
        return f.read()


def test_success_without_sidecar(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_out_') as out:
        write_dummy_images(img, ['frame_0001.png', 'frame_0002.JPG', 'notes.txt'])
        proc = run_cli(cli, [
            '--images', img,
            '--image-format', 'image_folder',
            '--sensor-id', 'cam0',
            '--out', out,
        ])
        sys.stdout.write(proc.stdout)
        sys.stderr.write(proc.stderr)
        if proc.returncode != 0:
            print('[fail] A: exit %d' % proc.returncode, file=sys.stderr)
            return 1
        if not assert_only_diag_and_artifacts(out):
            return 1
        text = read_diag(out)
        if 'mscal.diagnostics.v1' not in text:
            print('[fail] A: missing schema', file=sys.stderr)
            return 1
        if grep(text, 'frame_count') != '2':
            print('[fail] A: frame_count', file=sys.stderr)
            return 1
        if grep_bool(text, 'timestamps_provided') is not False:
            print('[fail] A: timestamps_provided', file=sys.stderr)
            return 1
        if grep_bool(text, 'timestamps_placeholder') is not True:
            print('[fail] A: timestamps_placeholder', file=sys.stderr)
            return 1
        if 'timestamps_are_placeholder' not in text:
            print('[fail] A: missing placeholder warning', file=sys.stderr)
            return 1
        if '.png' not in text or '.jpg' not in text:
            print('[fail] A: extension counts not normalized', file=sys.stderr)
            return 1
        arts = open(os.path.join(out, 'artifacts.yaml'), encoding='utf-8').read()
        if 'diagnostics.yaml' not in arts:
            print('[fail] A: artifacts missing diagnostics ref', file=sys.stderr)
            return 1
    print('[ok] A success without sidecar')
    return 0


def test_success_with_sidecar(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_out_') as out:
        write_dummy_images(img, ['frame_0001.png', 'frame_0002.png', 'frame_0003.png'])
        sidecar = os.path.join(img, 'timestamps.csv')
        with open(sidecar, 'w', encoding='utf-8') as f:
            f.write('filename,t\n')
            f.write('frame_0001.png,0.00\n')
            f.write('frame_0002.png,0.10\n')
            f.write('frame_0003.png,0.20\n')
        proc = run_cli(cli, [
            '--images', img,
            '--image-format', 'image_folder',
            '--timestamp-source', 'sidecar_csv',
            '--timestamp-file', sidecar,
            '--sensor-id', 'cam0',
            '--out', out,
        ])
        if proc.returncode != 0:
            print('[fail] B: exit %d' % proc.returncode, file=sys.stderr)
            sys.stderr.write(proc.stderr)
            return 1
        text = read_diag(out)
        if grep_bool(text, 'timestamps_provided') is not True:
            print('[fail] B: timestamps_provided', file=sys.stderr)
            return 1
        if grep_bool(text, 'timestamps_placeholder') is not False:
            print('[fail] B: timestamps_placeholder', file=sys.stderr)
            return 1
        for key, expected in (
            ('duration_s', '0.2'),
            ('median_dt_s', '0.1'),
            ('sample_rate_hz', '10'),
            ('gap_count', '0'),
        ):
            got = grep(text, key)
            if got is None or float(got) != float(expected):
                print('[fail] B: %s got %r want %s' % (key, got, expected),
                      file=sys.stderr)
                return 1
    print('[ok] B success with sidecar')
    return 0


def test_auto_format(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_out_') as out:
        write_dummy_images(img, ['a.png'])
        proc = run_cli(cli, [
            '--images', img,
            '--image-format', 'auto',
            '--sensor-id', 'cam0',
            '--out', out,
        ])
        if proc.returncode != 0:
            print('[fail] C: exit %d' % proc.returncode, file=sys.stderr)
            return 1
        text = read_diag(out)
        if grep(text, 'detected_format') != 'image_folder':
            print('[fail] C: detected_format', file=sys.stderr)
            return 1
    print('[ok] C auto format')
    return 0


def test_unsupported_format(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_out_') as out:
        write_dummy_images(img, ['a.png'])
        proc = run_cli(cli, [
            '--images', img,
            '--image-format', 'rosbag1',
            '--sensor-id', 'cam0',
            '--out', out,
        ])
        if proc.returncode != 1:
            print('[fail] D: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
        err = proc.stderr.lower()
        if 'unsupported' not in err and 'rosbag1' not in err:
            print('[fail] D: missing unsupported format message',
                  file=sys.stderr)
            return 1
    print('[ok] D unsupported format')
    return 0


def test_missing_directory(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_out_') as out:
        proc = run_cli(cli, [
            '--images', '/nonexistent/mscal_image_dir_12345',
            '--image-format', 'image_folder',
            '--sensor-id', 'cam0',
            '--out', out,
        ])
        if proc.returncode != 2:
            print('[fail] E: expected exit 2, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] E missing directory')
    return 0


def test_invalid_sidecar(cli):
    with tempfile.TemporaryDirectory(prefix='mscal_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_out_') as out:
        write_dummy_images(img, ['frame_0001.png'])
        sidecar = os.path.join(img, 'timestamps.csv')
        with open(sidecar, 'w', encoding='utf-8') as f:
            f.write('filename,t\n')
            f.write('frame_0001.png,not_a_number\n')
        proc = run_cli(cli, [
            '--images', img,
            '--image-format', 'image_folder',
            '--timestamp-source', 'sidecar_csv',
            '--timestamp-file', sidecar,
            '--sensor-id', 'cam0',
            '--out', out,
        ])
        if proc.returncode != 2:
            print('[fail] F: expected exit 2, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
        if not proc.stderr.strip():
            print('[fail] F: expected error message on stderr', file=sys.stderr)
            return 1
    print('[ok] F invalid sidecar')
    return 0


def test_both_imu_and_images(cli, imu_fixture):
    with tempfile.TemporaryDirectory(prefix='mscal_img_') as img, \
         tempfile.TemporaryDirectory(prefix='mscal_out_') as out:
        write_dummy_images(img, ['a.png'])
        proc = run_cli(cli, [
            '--imu', imu_fixture,
            '--images', img,
            '--sensor-id', 'cam0',
            '--out', out,
        ])
        if proc.returncode != 1:
            print('[fail] G: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] G both imu and images')
    return 0


def test_target_config_checkerboard(cli, tc_dir):
    yaml_path = os.path.join(tc_dir, 'checkerboard_7x10.yaml')
    proc = run_cli(cli, ['--target-config', yaml_path])
    sys.stdout.write(proc.stdout)
    sys.stderr.write(proc.stderr)
    if proc.returncode != 0:
        print('[fail] H: exit %d' % proc.returncode, file=sys.stderr)
        return 1
    if grep(proc.stdout, 'target_type') != 'checkerboard':
        print('[fail] H: target_type', file=sys.stderr)
        return 1
    if grep(proc.stdout, 'checkerboard_rows') != '7':
        print('[fail] H: checkerboard_rows', file=sys.stderr)
        return 1
    if grep(proc.stdout, 'checkerboard_cols') != '10':
        print('[fail] H: checkerboard_cols', file=sys.stderr)
        return 1
    sq = grep(proc.stdout, 'square_size_m')
    if sq is None or abs(float(sq) - 0.04) > 1e-9:
        print('[fail] H: square_size_m got %r' % sq, file=sys.stderr)
        return 1
    print('[ok] H target-config checkerboard')
    return 0


def test_target_config_aprilgrid(cli, tc_dir):
    yaml_path = os.path.join(tc_dir, 'aprilgrid_3x3.yaml')
    proc = run_cli(cli, ['--target-config', yaml_path])
    sys.stdout.write(proc.stdout)
    sys.stderr.write(proc.stderr)
    if proc.returncode != 0:
        print('[fail] I: exit %d' % proc.returncode, file=sys.stderr)
        return 1
    if grep(proc.stdout, 'target_type') != 'aprilgrid':
        print('[fail] I: target_type', file=sys.stderr)
        return 1
    if grep(proc.stdout, 'tag_rows') != '3':
        print('[fail] I: tag_rows', file=sys.stderr)
        return 1
    if grep(proc.stdout, 'tag_cols') != '3':
        print('[fail] I: tag_cols', file=sys.stderr)
        return 1
    ts = grep(proc.stdout, 'tag_size_m')
    if ts is None or abs(float(ts) - 0.088) > 1e-9:
        print('[fail] I: tag_size_m got %r' % ts, file=sys.stderr)
        return 1
    tsp = grep(proc.stdout, 'tag_spacing')
    if tsp is None or abs(float(tsp) - 0.3) > 1e-9:
        print('[fail] I: tag_spacing got %r' % tsp, file=sys.stderr)
        return 1
    if grep(proc.stdout, 'tag_family') != 'tag36h11':
        print('[fail] I: tag_family', file=sys.stderr)
        return 1
    print('[ok] I target-config aprilgrid')
    return 0


def test_target_config_missing_file(cli):
    proc = run_cli(cli, ['--target-config',
                         '/nonexistent/mscal_target_config_12345.yaml'])
    if proc.returncode != 2:
        print('[fail] J: expected exit 2, got %d' % proc.returncode, file=sys.stderr)
        return 1
    print('[ok] J target-config missing file')
    return 0


def test_target_config_unsupported_type(cli):
    with tempfile.NamedTemporaryFile(suffix='.yaml', mode='w', delete=False) as f:
        f.write("target_type: 'aruco'\n")
        tmp = f.name
    try:
        proc = run_cli(cli, ['--target-config', tmp])
        if proc.returncode != 1:
            print('[fail] K: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    finally:
        os.unlink(tmp)
    print('[ok] K target-config unsupported type')
    return 0


def test_target_config_with_images(cli, tc_dir):
    yaml_path = os.path.join(tc_dir, 'checkerboard_7x10.yaml')
    with tempfile.TemporaryDirectory(prefix='mscal_img_') as img:
        write_dummy_images(img, ['a.png'])
        proc = run_cli(cli, ['--target-config', yaml_path, '--images', img])
        if proc.returncode != 1:
            print('[fail] L: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] L target-config with images')
    return 0


def test_target_config_invalid_yaml(cli):
    with tempfile.NamedTemporaryFile(suffix='.yaml', mode='w', delete=False) as f:
        f.write("target_type: 'aprilgrid'\ntagRows: 6\n")
        tmp = f.name
    try:
        proc = run_cli(cli, ['--target-config', tmp])
        if proc.returncode != 1:
            print('[fail] N: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    finally:
        os.unlink(tmp)
    print('[ok] N target-config invalid/incomplete YAML')
    return 0


def test_target_config_with_out(cli, tc_dir):
    yaml_path = os.path.join(tc_dir, 'checkerboard_7x10.yaml')
    with tempfile.TemporaryDirectory(prefix='mscal_out_') as out:
        proc = run_cli(cli, ['--target-config', yaml_path, '--out', out])
        if proc.returncode != 1:
            print('[fail] M: expected exit 1, got %d' % proc.returncode,
                  file=sys.stderr)
            return 1
    print('[ok] M target-config with out')
    return 0


def main():
    if len(sys.argv) not in (2, 3):
        print('usage: e2e_inspect_dataset_images.py <mscal-cli> [<imu_fixture>]',
              file=sys.stderr)
        return 2
    cli = sys.argv[1]
    imu_fixture = sys.argv[2] if len(sys.argv) == 3 else ''
    if not os.access(cli, os.X_OK):
        print('[fail] not executable: ' + cli, file=sys.stderr)
        return 1

    rc = 0
    for fn in (
        test_success_without_sidecar,
        test_success_with_sidecar,
        test_auto_format,
        test_unsupported_format,
        test_missing_directory,
        test_invalid_sidecar,
    ):
        rc |= fn(cli)
    if imu_fixture and os.path.isfile(imu_fixture):
        rc |= test_both_imu_and_images(cli, imu_fixture)
        tc_dir = os.path.normpath(
            os.path.join(imu_fixture, '..', '..', 'target_configs'))
        if os.path.isdir(tc_dir):
            rc |= test_target_config_checkerboard(cli, tc_dir)
            rc |= test_target_config_aprilgrid(cli, tc_dir)
            rc |= test_target_config_missing_file(cli)
            rc |= test_target_config_unsupported_type(cli)
            rc |= test_target_config_with_images(cli, tc_dir)
            rc |= test_target_config_invalid_yaml(cli)
            rc |= test_target_config_with_out(cli, tc_dir)
        else:
            for letter in ('H', 'I', 'J', 'K', 'L', 'M', 'N'):
                print('[skip] %s target-config (no fixtures dir)' % letter)
    else:
        print('[skip] G both imu and images (no fixture)')
        for letter in ('H', 'I', 'J', 'K', 'L', 'M', 'N'):
            print('[skip] %s target-config (no fixture)' % letter)
    return rc


if __name__ == '__main__':
    sys.exit(main())
