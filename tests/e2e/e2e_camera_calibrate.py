#!/usr/bin/env python3
"""E2E: mscal-cli camera-calibrate (observations → intrinsics + reports)."""

import math
import os
import re
import struct
import subprocess
import sys
import tempfile


def _write_gray_bmp(path, width, height, pixel_fn):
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


def _write_checkerboard_bmp(path, inner_rows, inner_cols,
                            square_px=48, border_px=64):
    """Write a synthetic checkerboard BMP; returns (width, height) in pixels."""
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

    _write_gray_bmp(path, width, height, pixel)
    return width, height


PRODUCTION_OUTPUTS = frozenset([
    "result.yaml",
    "quality.yaml",
    "reprojection_report.yaml",
    "reprojection_residuals.yaml",
    "view_quality.csv",
    "quality_summary.yaml",
    "dataset_view_quality.csv",
    "dataset_quality_summary.yaml",
    "calibration_report.md",
    "artifacts.yaml",
])

CANONICAL_QUALITY_STATUS = frozenset([
    "passed",
    "passed_with_warnings",
    "failed",
])

EXPECTED_ARTIFACT_KEYS = frozenset([
    "result",
    "quality",
    "reprojection_report",
    "reprojection_residuals",
    "view_quality",
    "quality_summary",
    "dataset_view_quality",
    "dataset_quality_summary",
    "calibration_report",
])

SOLVER_ARTIFACT_FILES = [
    "result.yaml",
    "quality.yaml",
    "reprojection_report.yaml",
    "reprojection_residuals.yaml",
    "view_quality.csv",
    "quality_summary.yaml",
    "dataset_view_quality.csv",
    "dataset_quality_summary.yaml",
    "calibration_report.md",
    "artifacts.yaml",
]


def grep(text, key):
    m = re.search(r'^\s*' + re.escape(key) + r'\s*:\s*(.+?)\s*$', text,
                  flags=re.MULTILINE)
    return m.group(1).strip() if m else None


def artifact_keys(arts_text):
    keys = set()
    for line in arts_text.splitlines():
        m = re.match(r'^\s{2}(\w+)\s*:\s*.+$', line)
        if m:
            keys.add(m.group(1))
    return keys


def run_cli(cli, args):
    return subprocess.run([cli, "camera-calibrate"] + args,
                          capture_output=True, text=True)


def minimal_checkerboard_obs_yaml(corner_blocks, corner_count=None):
    """Build a minimal valid checkerboard target_observations YAML string."""
    if corner_count is None:
        corner_count = len(corner_blocks)
    corners_yaml = "\n".join(corner_blocks)
    return f"""schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: checkerboard
target_config:
  checkerboard_rows: 7
  checkerboard_cols: 10
  square_size: 0.04
observations:
  - frame_index: 0
    frame_path: /tmp/frame.bmp
    timestamp_ns: 1000000
    target_type: checkerboard
    success: true
    corner_count: {corner_count}
    corners:
{corners_yaml}
"""


def write_temp_obs_yaml(content):
    f = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False,
                                    encoding="utf-8")
    f.write(content)
    f.close()
    return f.name


def run_obs_preflight_case(cli, obs_yaml, label, expected_exit=2):
    """Run camera-calibrate with temporary observations; expect dataset error."""
    path = write_temp_obs_yaml(obs_yaml)
    try:
        with tempfile.TemporaryDirectory() as out:
            r = run_cli(cli, [
                "--observations", path,
                "--image-width", "640",
                "--image-height", "480",
                "--out", out,
            ])
            if r.returncode != expected_exit:
                print("[fail] %s expected exit %d, got %d" %
                      (label, expected_exit, r.returncode), file=sys.stderr)
                print(r.stderr, file=sys.stderr)
                return False
            if expected_exit == 2 and "(dataset)" not in r.stderr:
                print("[fail] %s should mention dataset phase" % label,
                      file=sys.stderr)
                return False
            if expected_exit == 2 and "dataset" not in r.stderr.lower():
                print("[fail] %s should use dataset-style wording" % label,
                      file=sys.stderr)
                return False
            if expected_exit == 2:
                if not assert_no_solver_artifacts(out):
                    return False
    finally:
        os.unlink(path)
    return True


def fixture_path(name):
    return os.path.join(os.path.dirname(__file__), "..", "fixtures",
                        "target_observations", name)


def bump_checkerboard_corner_in_yaml(text, view_index, corner_id, dx, dy):
    """Shift one corner's image coordinates (deterministic warning trigger)."""
    lines = text.splitlines()
    out = []
    cur_view = -1
    state = None
    for line in lines:
        m = re.match(r"^\s+- frame_index:\s*(\d+)", line)
        if m:
            cur_view = int(m.group(1))
            state = None
        if cur_view == view_index and re.match(
                r"^\s+- id:\s*%d" % corner_id, line):
            state = "id"
            out.append(line)
            continue
        if state == "id" and cur_view == view_index:
            mx = re.match(r"^(\s+image_x:\s*)([0-9.+-]+)", line)
            if mx:
                val = float(mx.group(2)) + dx
                out.append("%s%.6f" % (mx.group(1), val))
                state = "x"
                continue
        if state == "x" and cur_view == view_index:
            my = re.match(r"^(\s+image_y:\s*)([0-9.+-]+)", line)
            if my:
                val = float(my.group(2)) + dy
                out.append("%s%.6f" % (my.group(1), val))
                state = None
                continue
        out.append(line)
    return "\n".join(out) + "\n"


def make_warning_observations_yaml():
    """Synthetic checkerboard obs with a mild outlier for passed_with_warnings.

    Starts from checkerboard_calibration_synthetic.yaml and shifts view 0 /
    corner 0 by +8 px in image_x. On default profile this triggers
    residual_max_error_px warning (>5 px) without severe failure (<15 px).
    """
    base = open(fixture_path("checkerboard_calibration_synthetic.yaml"),
                encoding="utf-8").read()
    return bump_checkerboard_corner_in_yaml(base, 0, 0, 8.0, 0.0)


def assert_exact_output_dir(out_dir):
    names = set(os.listdir(out_dir))
    if names != PRODUCTION_OUTPUTS:
        print("[fail] unexpected output dir: " + ", ".join(sorted(names)),
              file=sys.stderr)
        return False
    return True


def assert_production_outputs_present(out_dir):
    for name in PRODUCTION_OUTPUTS:
        if not os.path.isfile(os.path.join(out_dir, name)):
            print("[fail] missing production output: " + name, file=sys.stderr)
            return False
    return True


def verify_result(result_text):
    if grep(result_text, "schema") != "mscal.camera_intrinsics.v1":
        print("[fail] result schema mismatch", file=sys.stderr)
        return False
    if grep(result_text, "solver_name") != "opencv_pinhole":
        print("[fail] solver_name mismatch", file=sys.stderr)
        return False
    if grep(result_text, "success") != "true":
        print("[fail] success not true", file=sys.stderr)
        return False
    if int(grep(result_text, "view_count") or "0") <= 0:
        print("[fail] view_count", file=sys.stderr)
        return False
    return True


def verify_quality(quality_text):
    if grep(quality_text, "schema") != "mscal.quality_report.v1":
        print("[fail] quality schema mismatch", file=sys.stderr)
        return False
    status = grep(quality_text, "status")
    if status not in CANONICAL_QUALITY_STATUS:
        print("[fail] quality status: " + str(status), file=sys.stderr)
        return False
    if grep(quality_text, "calibration_type") != "camera_intrinsics":
        print("[fail] calibration_type", file=sys.stderr)
        return False
    if grep(quality_text, "solver_name") != "opencv_pinhole":
        print("[fail] quality solver_name", file=sys.stderr)
        return False
    if "reprojection_metrics:" not in quality_text:
        print("[fail] reprojection_metrics block missing", file=sys.stderr)
        return False
    for key in (
        "reprojection_rmse_px:",
        "reprojection_max_error_px:",
        "reprojection_report_available_ok:",
    ):
        if key not in quality_text:
            print("[fail] quality missing " + key, file=sys.stderr)
            return False
    if "residual_metrics:" not in quality_text:
        print("[fail] residual_metrics block missing", file=sys.stderr)
        return False
    for key in (
        "residual_rmse_px:",
        "residual_max_error_px:",
        "residual_report_available_ok:",
        "residual_metrics_match_reprojection_ok:",
        "residual_max_error_ok:",
    ):
        if key not in quality_text:
            print("[fail] quality missing " + key, file=sys.stderr)
            return False
    if "quality_summary:" not in quality_text:
        print("[fail] quality_summary block missing", file=sys.stderr)
        return False
    for key in (
        "view_count:",
        "correspondence_count:",
        "rms_reprojection_error_px:",
        "decision_summary:",
    ):
        if key not in quality_text:
            print("[fail] quality_summary missing " + key, file=sys.stderr)
            return False
    if "gate_results:" not in quality_text:
        print("[fail] gate_results block missing", file=sys.stderr)
        return False
    if "decision:" not in quality_text:
        print("[fail] gate_results missing decision entries", file=sys.stderr)
        return False
    return True


def verify_residuals(residuals_text):
    if grep(residuals_text, "schema") != "mscal.camera_reprojection_residuals.v1":
        print("[fail] residuals schema mismatch", file=sys.stderr)
        return False
    if "residual_convention:" not in residuals_text:
        print("[fail] residual_convention missing", file=sys.stderr)
        return False
    if "projected_x_minus_observed_x" not in residuals_text:
        print("[fail] residual convention x missing", file=sys.stderr)
        return False
    if int(grep(residuals_text, "view_count") or "0") <= 0:
        print("[fail] residuals view_count", file=sys.stderr)
        return False
    if int(grep(residuals_text, "total_point_count") or "0") <= 0:
        print("[fail] residuals total_point_count", file=sys.stderr)
        return False
    if "views:" not in residuals_text or "corners:" not in residuals_text:
        print("[fail] residuals views/corners sections missing", file=sys.stderr)
        return False
    if "row:" not in residuals_text or "col:" not in residuals_text:
        print("[fail] residuals row/col missing", file=sys.stderr)
        return False
    rmse = grep(residuals_text, "rmse_px")
    if rmse is None:
        print("[fail] residuals rmse_px missing", file=sys.stderr)
        return False
    try:
        if not math.isfinite(float(rmse)):
            print("[fail] residuals rmse_px not finite", file=sys.stderr)
            return False
    except ValueError:
        print("[fail] residuals rmse_px not numeric", file=sys.stderr)
        return False
    return True


def verify_reprojection(reproj_text):
    if grep(reproj_text, "schema") != "mscal.camera_reprojection_report.v1":
        print("[fail] reprojection schema mismatch", file=sys.stderr)
        return False
    rmse = grep(reproj_text, "rmse_px")
    if rmse is None:
        print("[fail] rmse_px missing", file=sys.stderr)
        return False
    try:
        if not math.isfinite(float(rmse)):
            print("[fail] rmse_px not finite", file=sys.stderr)
            return False
    except ValueError:
        print("[fail] rmse_px not numeric", file=sys.stderr)
        return False
    if int(grep(reproj_text, "view_count") or "0") <= 0:
        print("[fail] reprojection view_count", file=sys.stderr)
        return False
    if int(grep(reproj_text, "total_point_count") or "0") <= 0:
        print("[fail] reprojection total_point_count", file=sys.stderr)
        return False
    if "views:" not in reproj_text:
        print("[fail] reprojection views section missing", file=sys.stderr)
        return False
    return True


def verify_quality_summary(summary_text):
    """M7a quality_summary.yaml: aggregates + documented outlier method."""
    if grep(summary_text, "schema") != "mscal.camera_quality_summary.v1":
        print("[fail] quality_summary schema mismatch", file=sys.stderr)
        return False
    if grep(summary_text, "informational_only") != "true":
        print("[fail] quality_summary missing informational_only", file=sys.stderr)
        return False
    for key in (
        "view_count:",
        "total_observation_count:",
        "overall_rmse_px:",
        "median_view_rmse_px:",
        "p95_view_rmse_px:",
        "max_view_rmse_px:",
    ):
        if key not in summary_text:
            print("[fail] quality_summary missing " + key, file=sys.stderr)
            return False
    if "outlier_candidates:" not in summary_text:
        print("[fail] quality_summary missing outlier_candidates", file=sys.stderr)
        return False
    if grep(summary_text, "method") != "median_mad_z3":
        print("[fail] quality_summary outlier method mismatch", file=sys.stderr)
        return False
    if "no views are removed" not in summary_text:
        print("[fail] quality_summary must document informational-only outliers",
              file=sys.stderr)
        return False
    if "worst_views:" not in summary_text:
        print("[fail] quality_summary missing worst_views", file=sys.stderr)
        return False
    if "worst_rank:" not in summary_text:
        print("[fail] quality_summary missing worst_rank entries", file=sys.stderr)
        return False
    return True


def verify_view_quality_csv(csv_text):
    """M7a view_quality.csv: per-view rows ranked worst-first."""
    lines = [ln for ln in csv_text.splitlines() if ln.strip()]
    if not lines:
        print("[fail] view_quality.csv empty", file=sys.stderr)
        return False
    header = lines[0].split(",")
    for col in ("worst_rank", "view_index", "frame_path", "point_count",
                "rmse_px", "mean_error_px", "max_error_px",
                "outlier_candidate"):
        if col not in header:
            print("[fail] view_quality.csv missing column " + col,
                  file=sys.stderr)
            return False
    if len(lines) < 2:
        print("[fail] view_quality.csv has no data rows", file=sys.stderr)
        return False
    if not lines[1].startswith("1,"):
        print("[fail] view_quality.csv first data row should be worst_rank 1",
              file=sys.stderr)
        return False
    return True


def verify_dataset_quality_summary(summary_text):
    """M7b dataset_quality_summary.yaml: advisory preflight assessment."""
    if grep(summary_text, "schema") != "mscal.camera_dataset_preflight.v1":
        print("[fail] dataset_quality_summary schema mismatch", file=sys.stderr)
        return False
    if grep(summary_text, "advisory_only") != "true":
        print("[fail] dataset_quality_summary missing advisory_only",
              file=sys.stderr)
        return False
    for key in (
        "total_input_frame_count:",
        "detected_view_count:",
        "detection_ratio:",
        "observation_count_distribution:",
        "coverage:",
        "covered_cell_count:",
        "centroid_distribution:",
        "scale_distribution:",
        "orientation_diversity:",
        "redundancy:",
        "sharpness:",
        "findings:",
        "readiness:",
        "classification:",
    ):
        if key not in summary_text:
            print("[fail] dataset_quality_summary missing " + key,
                  file=sys.stderr)
            return False
    if "no 3D pose is computed" not in summary_text:
        print("[fail] dataset_quality_summary must label image-space proxies",
              file=sys.stderr)
        return False
    if "no views are removed or deselected" not in summary_text:
        print("[fail] dataset_quality_summary must document advisory-only "
              "redundancy", file=sys.stderr)
        return False
    if "does not replace or modify the post-calibration quality gate" \
            not in summary_text:
        print("[fail] dataset_quality_summary readiness must be advisory",
              file=sys.stderr)
        return False
    classification = grep(summary_text, "classification")
    if classification not in ("ready", "caution", "insufficient"):
        print("[fail] dataset_quality_summary classification: "
              + str(classification), file=sys.stderr)
        return False
    return True


def verify_dataset_view_quality_csv(csv_text):
    """M7b dataset_view_quality.csv: one row per input view."""
    lines = [ln for ln in csv_text.splitlines() if ln.strip()]
    if not lines:
        print("[fail] dataset_view_quality.csv empty", file=sys.stderr)
        return False
    header = lines[0].split(",")
    for col in ("view_index", "frame_path", "detected", "observation_count",
                "centroid_x_norm", "bbox_area_ratio", "orientation_deg",
                "aspect_ratio", "coverage_cell_count", "sharpness",
                "redundancy_candidate", "notes"):
        if col not in header:
            print("[fail] dataset_view_quality.csv missing column " + col,
                  file=sys.stderr)
            return False
    if len(lines) < 2:
        print("[fail] dataset_view_quality.csv has no data rows",
              file=sys.stderr)
        return False
    return True


def verify_calibration_report(md_text, target_type=None, expect_failed=False,
                              expect_warnings=False):
    for heading in (
        "Camera Calibration Report",
        "## Quality",
        "## Intrinsics",
        "## Reprojection Metrics",
        "## Residual Metrics",
        "## Top Views",
        "## Quality Diagnostics",
        "## Dataset Preflight",
    ):
        if heading not in md_text:
            print("[fail] calibration_report.md missing: " + heading,
                  file=sys.stderr)
            return False
    for token in (
        "view_count:",
        "correspondence_count:",
        "rms_reprojection_error_px:",
        "decision:",
    ):
        if token not in md_text:
            print("[fail] calibration_report.md missing " + token, file=sys.stderr)
            return False
    if "## Quality Gate Decisions" not in md_text:
        print("[fail] calibration_report.md missing Quality Gate Decisions",
              file=sys.stderr)
        return False
    if "| gate | measured | threshold | decision | reason |" not in md_text:
        print("[fail] calibration_report.md missing gate decision table",
              file=sys.stderr)
        return False
    if expect_failed:
        if "status: failed" not in md_text:
            print("[fail] failed calibration report missing status: failed",
                  file=sys.stderr)
            return False
        if "**QUALITY GATE FAILED**" not in md_text:
            print("[fail] failed calibration report missing failure banner",
                  file=sys.stderr)
            return False
    if expect_warnings:
        if "passed_with_warnings" not in md_text:
            print("[fail] warning calibration report missing passed_with_warnings",
                  file=sys.stderr)
            return False
        if "warning" not in md_text.lower():
            print("[fail] warning calibration report missing warning wording",
                  file=sys.stderr)
            return False
    if target_type is not None and ("target_type: " + target_type) not in md_text:
        print("[fail] calibration_report.md missing target_type: " + target_type,
              file=sys.stderr)
        return False
    return True


def verify_artifacts(out_dir, arts_text, expected_keys=EXPECTED_ARTIFACT_KEYS):
    keys = artifact_keys(arts_text)
    if keys != expected_keys:
        print("[fail] artifacts keys " + str(sorted(keys)) +
              " expected " + str(sorted(expected_keys)), file=sys.stderr)
        return False
    for key in expected_keys:
        rel = grep(arts_text, key)
        if not rel:
            print("[fail] artifacts.yaml missing " + key, file=sys.stderr)
            return False
        if os.path.dirname(rel) not in ("", "."):
            print("[fail] artifacts.yaml indexed path is not a direct file: "
                  + rel, file=sys.stderr)
            return False
        path = os.path.join(out_dir, rel)
        if not os.path.isfile(path):
            print("[fail] indexed artifact missing: " + path, file=sys.stderr)
            return False
    return True


def assert_no_solver_artifacts(output_dir):
    """Contract check for dataset/input error paths (exit 2).

    We expect camera-calibrate to fail before solver/writer, so none of the
    solver-run artifacts should exist, and artifacts.yaml should not be
    written.
    """
    for fname in SOLVER_ARTIFACT_FILES:
        path = os.path.join(output_dir, fname)
        if os.path.exists(path):
            print("[fail] unexpected solver artifact written on input error: "
                  + fname, file=sys.stderr)
            return False
    return True


def test_detect_calibrate_pipeline_smoke(cli):
    """L. Pipeline smoke: detect-targets-debug → camera-calibrate handoff.

    Verifies that target_observations.yaml written by detect-targets-debug can
    be consumed by camera-calibrate without a schema or format error.  The
    synthetic single-view geometry is intentionally degenerate so calibration
    quality is not asserted; only the CLI handoff and artifact generation are
    checked.  Exit 3 (quality gate failure) is accepted alongside exit 0.
    """
    with tempfile.TemporaryDirectory(prefix="mscal_pipe_img_") as img_dir, \
         tempfile.TemporaryDirectory(prefix="mscal_pipe_det_") as det_out, \
         tempfile.TemporaryDirectory(prefix="mscal_pipe_cal_") as cal_out:

        # Write one synthetic 7×10 inner-corner checkerboard image.
        bmp_path = os.path.join(img_dir, "board.bmp")
        img_w, img_h = _write_checkerboard_bmp(bmp_path,
                                               inner_rows=7, inner_cols=10,
                                               square_px=48, border_px=64)

        # Step 1: detect-targets-debug
        det = subprocess.run(
            [cli, "detect-targets-debug",
             "--images", img_dir,
             "--image-format", "image_folder",
             "--sensor-id", "cam0",
             "--target", "checkerboard",
             "--checkerboard-rows", "7",
             "--checkerboard-cols", "10",
             "--square-size", "0.04",
             "--out", det_out],
            capture_output=True, text=True)
        sys.stdout.write(det.stdout)
        sys.stderr.write(det.stderr)
        if det.returncode != 0:
            print("[fail] L: detect exit %d" % det.returncode, file=sys.stderr)
            return 1

        obs_path = os.path.join(det_out, "target_observations.yaml")
        if not os.path.isfile(obs_path):
            print("[fail] L: target_observations.yaml missing", file=sys.stderr)
            return 1
        obs_text = open(obs_path, encoding="utf-8").read()
        if "mscal.target_observations.v1" not in obs_text:
            print("[fail] L: observations schema missing", file=sys.stderr)
            return 1
        if "frame_index:" not in obs_text:
            print("[fail] L: no observation block in output", file=sys.stderr)
            return 1

        # Step 2: camera-calibrate (relaxed profile; single-view geometry is
        # degenerate so exit 0 or 3 are both acceptable)
        cal = run_cli(cli, [
            "--observations", obs_path,
            "--image-width",  str(img_w),
            "--image-height", str(img_h),
            "--profile", "relaxed",
            "--out", cal_out,
        ])
        sys.stdout.write(cal.stdout)
        sys.stderr.write(cal.stderr)
        if cal.returncode not in (0, 3):
            print("[fail] L: calibrate exit %d (expected 0 or 3)"
                  % cal.returncode, file=sys.stderr)
            return 1
        if not assert_production_outputs_present(cal_out):
            return 1

    print("[ok] L pipeline smoke: detect → calibrate handoff verified "
          "(calibrate exit %d)" % cal.returncode)
    return 0


def main():
    if len(sys.argv) < 2:
        print("usage: e2e_camera_calibrate.py <mscal-cli>", file=sys.stderr)
        return 2

    cli = sys.argv[1]
    obs = fixture_path("checkerboard_calibration_synthetic.yaml")
    obs_three = fixture_path("checkerboard_calibration_three_views.yaml")
    if not os.path.isfile(obs) or not os.path.isfile(obs_three):
        print("[fail] missing calibration fixtures", file=sys.stderr)
        return 2

    # A. Success with default profile — five production files
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_") as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--solver", "opencv_pinhole",
            "--camera-model", "pinhole",
            "--profile", "default",
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 0:
            print("[fail] success case exit " + str(r.returncode), file=sys.stderr)
            print(r.stderr, file=sys.stderr)
            return 1
        if not assert_exact_output_dir(out):
            return 1
        with open(os.path.join(out, "result.yaml")) as f:
            if not verify_result(f.read()):
                return 1
        with open(os.path.join(out, "quality.yaml")) as f:
            qtext = f.read()
            if not verify_quality(qtext):
                return 1
            qstatus = grep(qtext, "status")
            if qstatus != "passed":
                print("[fail] expected quality status passed, got " +
                      str(qstatus), file=sys.stderr)
                return 1
            if "unsupported option ignored: checkerboard_cols" in qtext:
                print("[fail] checkerboard_cols must not trigger solver warning",
                      file=sys.stderr)
                return 1
        combined_log = r.stdout + r.stderr
        if "unsupported option ignored: checkerboard_cols" in combined_log:
            print("[fail] checkerboard_cols warning on stderr/stdout", file=sys.stderr)
            return 1
        with open(os.path.join(out, "reprojection_report.yaml")) as f:
            if not verify_reprojection(f.read()):
                return 1
        with open(os.path.join(out, "reprojection_residuals.yaml")) as f:
            if not verify_residuals(f.read()):
                return 1
        with open(os.path.join(out, "quality_summary.yaml")) as f:
            if not verify_quality_summary(f.read()):
                return 1
        with open(os.path.join(out, "view_quality.csv")) as f:
            if not verify_view_quality_csv(f.read()):
                return 1
        with open(os.path.join(out, "dataset_quality_summary.yaml")) as f:
            if not verify_dataset_quality_summary(f.read()):
                return 1
        with open(os.path.join(out, "dataset_view_quality.csv")) as f:
            if not verify_dataset_view_quality_csv(f.read()):
                return 1
        with open(os.path.join(out, "calibration_report.md")) as f:
            md = f.read()
            if not verify_calibration_report(md):
                return 1
            if ("status: " + qstatus) not in md:
                print("[fail] calibration_report.md status mismatch", file=sys.stderr)
                return 1
        with open(os.path.join(out, "artifacts.yaml")) as f:
            if not verify_artifacts(out, f.read()):
                return 1
        combined_log = r.stdout + r.stderr
        if "(done)" not in combined_log:
            print("[fail] success case should mention done phase", file=sys.stderr)
            return 1
        if "artifacts written" not in combined_log.lower():
            print("[fail] success case should mention artifacts written",
                  file=sys.stderr)
            return 1

    # A1b. Synthetic AprilGrid target observations calibrate successfully
    april = fixture_path("aprilgrid_synthetic.yaml")
    if not os.path.isfile(april):
        print("[fail] missing aprilgrid synthetic fixture", file=sys.stderr)
        return 2
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_april_") as out:
        r = run_cli(cli, [
            "--observations", april,
            "--image-width", "640",
            "--image-height", "480",
            "--solver", "opencv_pinhole",
            "--camera-model", "pinhole",
            "--profile", "default",
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 0:
            print("[fail] aprilgrid case exit " + str(r.returncode), file=sys.stderr)
            print(r.stderr, file=sys.stderr)
            return 1
        if not assert_exact_output_dir(out):
            return 1
        with open(os.path.join(out, "result.yaml")) as f:
            if not verify_result(f.read()):
                return 1
        with open(os.path.join(out, "quality.yaml")) as f:
            qtext = f.read()
            if not verify_quality(qtext):
                return 1
            qstatus = grep(qtext, "status")
            if qstatus == "failed":
                print("[fail] aprilgrid quality must not be failed", file=sys.stderr)
                return 1
        with open(os.path.join(out, "reprojection_report.yaml")) as f:
            if not verify_reprojection(f.read()):
                return 1
        with open(os.path.join(out, "reprojection_residuals.yaml")) as f:
            if not verify_residuals(f.read()):
                return 1
        with open(os.path.join(out, "calibration_report.md")) as f:
            md = f.read()
            if not verify_calibration_report(md, target_type="aprilgrid"):
                return 1
            if ("status: " + qstatus) not in md:
                print("[fail] calibration_report.md status mismatch", file=sys.stderr)
                return 1
        with open(os.path.join(out, "artifacts.yaml")) as f:
            if not verify_artifacts(out, f.read()):
                return 1

    # A2. Stale unrelated file is kept but not indexed
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_stale_") as out:
        stale = os.path.join(out, "old_notes.txt")
        with open(stale, "w") as f:
            f.write("leftover\n")
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 0:
            print("[fail] stale-dir case exit " + str(r.returncode), file=sys.stderr)
            return 1
        if not os.path.isfile(stale):
            print("[fail] stale unrelated file was removed", file=sys.stderr)
            return 1
        if not assert_production_outputs_present(out):
            return 1
        with open(os.path.join(out, "artifacts.yaml")) as f:
            if not verify_artifacts(out, f.read()):
                return 1

    # A3. Overwrite existing production files in non-empty --out
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_ovr_") as out:
        for name in PRODUCTION_OUTPUTS:
            with open(os.path.join(out, name), "w") as f:
                f.write("stale: true\n")
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 0:
            print("[fail] overwrite case exit " + str(r.returncode), file=sys.stderr)
            return 1
        with open(os.path.join(out, "result.yaml")) as f:
            if not verify_result(f.read()):
                return 1

    # B. CLI missing --observations (CLI11 required-option error)
    r = run_cli(cli, [
        "--image-width", "640",
        "--image-height", "480",
        "--out", tempfile.gettempdir(),
    ])
    if r.returncode == 0:
        print("[fail] missing --observations should not exit 0", file=sys.stderr)
        return 1
    if "observations" not in (r.stderr + r.stdout).lower():
        print("[fail] missing --observations message unclear", file=sys.stderr)
        return 1

    # C. Missing observations path on disk
    r = run_cli(cli, [
        "--observations", "/nonexistent/mscal_observations.yaml",
        "--image-width", "640",
        "--image-height", "480",
        "--out", tempfile.gettempdir(),
    ])
    if r.returncode != 2:
        print("[fail] missing file expected exit 2, got " + str(r.returncode),
              file=sys.stderr)
        return 1
    if "(dataset)" not in r.stderr:
        print("[fail] missing file should mention dataset phase", file=sys.stderr)
        return 1
    if "target observations" not in r.stderr.lower():
        print("[fail] missing file should mention target observations",
              file=sys.stderr)
        return 1

    # D. Invalid image size
    with tempfile.TemporaryDirectory() as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "0",
            "--image-height", "480",
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] invalid width expected exit 1", file=sys.stderr)
            return 1

    # E. Invalid observations YAML
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        f.write("schema: wrong.schema.v0\nobservations: []\n")
        bad_yaml = f.name
    try:
        with tempfile.TemporaryDirectory() as out:
            r = run_cli(cli, [
                "--observations", bad_yaml,
                "--image-width", "640",
                "--image-height", "480",
                "--out", out,
            ])
            if r.returncode != 2:
                print("[fail] bad schema expected exit 2, got " +
                      str(r.returncode), file=sys.stderr)
                return 1
            if "(dataset)" not in r.stderr:
                print("[fail] bad schema should mention dataset phase",
                      file=sys.stderr)
                return 1
            if ("invalid target observations" not in r.stderr.lower() and
                    "dataset" not in r.stderr.lower()):
                print("[fail] bad schema should use dataset-style wording",
                      file=sys.stderr)
                return 1
            if not assert_no_solver_artifacts(out):
                return 1
    finally:
        os.unlink(bad_yaml)

    # F. Unsupported solver
    with tempfile.TemporaryDirectory() as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--solver", "does_not_exist",
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] unsupported solver expected exit 1, got " +
                  str(r.returncode), file=sys.stderr)
            return 1

    # G. Sensor ID mismatch
    with tempfile.TemporaryDirectory() as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--sensor-id", "cam1",
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] sensor mismatch expected exit 1, got " +
                  str(r.returncode), file=sys.stderr)
            return 1

    # H. Invalid profile
    with tempfile.TemporaryDirectory() as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--profile", "unknown",
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] invalid profile expected exit 1, got " +
                  str(r.returncode), file=sys.stderr)
            return 1

    # I. Quality failure still writes all six files (exit 3)
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_qf_") as out:
        r = run_cli(cli, [
            "--observations", obs_three,
            "--image-width", "640",
            "--image-height", "480",
            "--profile", "default",
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 3:
            print("[fail] quality fail expected exit 3, got " + str(r.returncode),
                  file=sys.stderr)
            return 1
        if not assert_exact_output_dir(out):
            return 1
        with open(os.path.join(out, "quality.yaml")) as f:
            qtext = f.read()
            qstatus = grep(qtext, "status")
            if qstatus != "failed":
                print("[fail] expected quality status failed", file=sys.stderr)
                return 1
            if "quality_summary:" not in qtext:
                print("[fail] quality fail case should include quality_summary",
                      file=sys.stderr)
                return 1
            if "residual_metrics:" not in qtext:
                print("[fail] quality fail case should still emit residual_metrics",
                      file=sys.stderr)
                return 1
            if "gate_results:" not in qtext:
                print("[fail] quality fail case should emit gate_results",
                      file=sys.stderr)
                return 1
            if "decision: fail" not in qtext:
                print("[fail] quality fail case should include failed gate decision",
                      file=sys.stderr)
                return 1
        with open(os.path.join(out, "reprojection_report.yaml")) as f:
            if not verify_reprojection(f.read()):
                return 1
        with open(os.path.join(out, "reprojection_residuals.yaml")) as f:
            if not verify_residuals(f.read()):
                return 1
        with open(os.path.join(out, "calibration_report.md")) as f:
            md = f.read()
            if not verify_calibration_report(md, expect_failed=True):
                return 1
            if "status: " + qstatus not in md:
                print("[fail] calibration_report.md status mismatch",
                      file=sys.stderr)
                return 1
            if "code 3" not in md:
                print("[fail] failed report should mention exit code 3",
                      file=sys.stderr)
                return 1
        with open(os.path.join(out, "artifacts.yaml")) as f:
            if not verify_artifacts(out, f.read()):
                return 1
        if "(quality)" not in r.stderr:
            print("[fail] quality failure should mention quality phase", file=sys.stderr)
            return 1
        if "quality gates failed" not in r.stderr.lower():
            print("[fail] quality failure should state gates failed", file=sys.stderr)
            return 1
        if "artifacts were written" not in r.stderr.lower():
            print("[fail] quality failure should note artifacts were written",
                  file=sys.stderr)
            return 1
        if "quality.yaml" not in r.stderr:
            print("[fail] quality failure should reference quality.yaml",
                  file=sys.stderr)
            return 1
        if "calibration_report.md" not in r.stderr:
            print("[fail] quality failure should reference calibration_report.md",
                  file=sys.stderr)
            return 1

    # J. Empty observations → dataset/input error (exit 2), not quality failure
    empty_obs = write_temp_obs_yaml("""schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: checkerboard
target_config:
  checkerboard_rows: 7
  checkerboard_cols: 10
  square_size: 0.04
observations: []
""")
    try:
        with tempfile.TemporaryDirectory() as out:
            r = run_cli(cli, [
                "--observations", empty_obs,
                "--image-width", "640",
                "--image-height", "480",
                "--out", out,
            ])
            if r.returncode != 2:
                print("[fail] empty observations expected exit 2, got " +
                      str(r.returncode), file=sys.stderr)
                return 1
            if "(dataset)" not in r.stderr:
                print("[fail] empty observations should mention dataset phase",
                      file=sys.stderr)
                return 1
            if "dataset" not in r.stderr.lower():
                print("[fail] empty observations should use dataset-style wording",
                      file=sys.stderr)
                return 1
            if "no target observations" not in r.stderr.lower():
                print("[fail] empty observations message unclear", file=sys.stderr)
                return 1
            if not assert_no_solver_artifacts(out):
                return 1
    finally:
        os.unlink(empty_obs)

    # J1. corner_count mismatch with corners sequence size → exit 2
    corner_line = """      - id: 0
        image_x: 100.0
        image_y: 100.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0"""
    mismatch_yaml = minimal_checkerboard_obs_yaml([corner_line], corner_count=2)
    if not run_obs_preflight_case(cli, mismatch_yaml,
                                  "corner_count mismatch"):
        return 1

    # J2. negative corner id → exit 2 (not CLI argument error)
    neg_yaml = minimal_checkerboard_obs_yaml(["""      - id: -1
        image_x: 100.0
        image_y: 100.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0"""])
    if not run_obs_preflight_case(cli, neg_yaml, "negative corner id"):
        return 1

    # J3. duplicate corner id within a view → exit 2
    dup_yaml = minimal_checkerboard_obs_yaml([
        """      - id: 0
        image_x: 100.0
        image_y: 100.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0""",
        """      - id: 0
        image_x: 120.0
        image_y: 100.0
        object_x: 0.04
        object_y: 0.0
        object_z: 0.0""",
    ])
    if not run_obs_preflight_case(cli, dup_yaml, "duplicate corner id"):
        return 1

    # J4. non-finite image coordinate → exit 2
    nan_yaml = minimal_checkerboard_obs_yaml(["""      - id: 0
        image_x: .nan
        image_y: 100.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0"""])
    if not run_obs_preflight_case(cli, nan_yaml, "non-finite image coordinate"):
        return 1

    # K2. EuRoC-scale int64 timestamp_ns (observations reader regression)
    euroc_ts = 1403708994187836928
    with open(obs, encoding="utf-8") as f:
        large_ts_obs = re.sub(
            r"(?m)^(\s*timestamp_ns:\s*)\d+",
            lambda m: m.group(1) + str(euroc_ts),
            f.read(),
        )
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False,
                                     encoding="utf-8") as f:
        f.write(large_ts_obs)
        large_ts_path = f.name
    try:
        with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_euroc_ts_") as out:
            r = run_cli(cli, [
                "--observations", large_ts_path,
                "--image-width", "640",
                "--image-height", "480",
                "--solver", "opencv_pinhole",
                "--camera-model", "pinhole",
                "--profile", "default",
                "--sensor-id", "cam0",
                "--out", out,
            ])
            if r.returncode != 0:
                print("[fail] large timestamp_ns exit " + str(r.returncode),
                      file=sys.stderr)
                print(r.stderr, file=sys.stderr)
                return 1
            if "timestamp_ns" in r.stderr and "bad conversion" in r.stderr:
                print("[fail] timestamp_ns parse error on large ns values",
                      file=sys.stderr)
                return 1
            if not assert_exact_output_dir(out):
                return 1
            with open(os.path.join(out, "quality.yaml")) as f:
                if grep(f.read(), "status") != "passed":
                    print("[fail] large timestamp_ns quality not passed",
                          file=sys.stderr)
                    return 1
    finally:
        os.unlink(large_ts_path)

    # M. passed_with_warnings — full solver artifact set (exit 0)
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False,
                                      encoding="utf-8") as f:
        f.write(make_warning_observations_yaml())
        warning_obs = f.name
    try:
        with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_warn_") as out:
            r = run_cli(cli, [
                "--observations", warning_obs,
                "--image-width", "640",
                "--image-height", "480",
                "--solver", "opencv_pinhole",
                "--camera-model", "pinhole",
                "--profile", "default",
                "--sensor-id", "cam0",
                "--out", out,
            ])
            if r.returncode != 0:
                print("[fail] warning case expected exit 0, got " +
                      str(r.returncode), file=sys.stderr)
                print(r.stderr, file=sys.stderr)
                return 1
            if not assert_exact_output_dir(out):
                return 1
            with open(os.path.join(out, "quality.yaml")) as f:
                qtext = f.read()
                if not verify_quality(qtext):
                    return 1
                qstatus = grep(qtext, "status")
                if qstatus != "passed_with_warnings":
                    print("[fail] warning case expected passed_with_warnings, "
                          "got " + str(qstatus), file=sys.stderr)
                    return 1
                if "residual_max_error_ok: false" not in qtext:
                    print("[fail] warning case should flag residual_max_error",
                          file=sys.stderr)
                    return 1
                if "decision: warning" not in qtext:
                    print("[fail] warning case should include gate warning "
                          "decision", file=sys.stderr)
                    return 1
            with open(os.path.join(out, "reprojection_report.yaml")) as f:
                if not verify_reprojection(f.read()):
                    return 1
            with open(os.path.join(out, "reprojection_residuals.yaml")) as f:
                if not verify_residuals(f.read()):
                    return 1
            with open(os.path.join(out, "calibration_report.md")) as f:
                md = f.read()
                if not verify_calibration_report(md, expect_warnings=True):
                    return 1
                if ("status: " + qstatus) not in md:
                    print("[fail] warning report status mismatch", file=sys.stderr)
                    return 1
            with open(os.path.join(out, "artifacts.yaml")) as f:
                if not verify_artifacts(out, f.read()):
                    return 1
    finally:
        os.unlink(warning_obs)

    # K. Relaxed profile — same production outputs
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_rel_") as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--profile", "relaxed",
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 0:
            print("[fail] relaxed profile exit " + str(r.returncode), file=sys.stderr)
            return 1
        if not assert_exact_output_dir(out):
            return 1
        with open(os.path.join(out, "quality.yaml")) as f:
            if grep(f.read(), "profile") != "relaxed":
                print("[fail] relaxed profile field", file=sys.stderr)
                return 1

    rc = test_detect_calibrate_pipeline_smoke(cli)
    if rc != 0:
        return rc

    # --camera-config cases (M6e1) -------------------------------------------

    def write_sensor_yaml(path, width, height):
        with open(path, "w") as f:
            f.write("resolution: [%d, %d]\n" % (width, height))

    # N-A. Success with --camera-config only (no explicit dimensions).
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_cfg_") as cfg_dir, \
         tempfile.TemporaryDirectory(prefix="mscal_cam_cal_cfgout_") as out:
        cfg = os.path.join(cfg_dir, "sensor.yaml")
        write_sensor_yaml(cfg, 640, 480)
        r = run_cli(cli, [
            "--observations", obs,
            "--camera-config", cfg,
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 0:
            print("[fail] N-A: camera-config only exit " + str(r.returncode),
                  file=sys.stderr)
            print(r.stderr, file=sys.stderr)
            return 1
        if not assert_exact_output_dir(out):
            return 1
        with open(os.path.join(out, "result.yaml")) as f:
            if not verify_result(f.read()):
                return 1
    print("[ok] N-A: --camera-config only (no explicit dimensions)")

    # N-B. Explicit dimensions + matching --camera-config → success.
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_cfg_match_") as cfg_dir, \
         tempfile.TemporaryDirectory(prefix="mscal_cam_cal_matchout_") as out:
        cfg = os.path.join(cfg_dir, "sensor.yaml")
        write_sensor_yaml(cfg, 640, 480)
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--image-height", "480",
            "--camera-config", cfg,
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 0:
            print("[fail] N-B: matching config exit " + str(r.returncode),
                  file=sys.stderr)
            print(r.stderr, file=sys.stderr)
            return 1
        if not assert_exact_output_dir(out):
            return 1
    print("[ok] N-B: explicit dimensions + matching --camera-config")

    # N-C. Explicit dimensions mismatch --camera-config → exit 1.
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_cfg_mism_") as cfg_dir, \
         tempfile.TemporaryDirectory(prefix="mscal_cam_cal_mismout_") as out:
        cfg = os.path.join(cfg_dir, "sensor.yaml")
        write_sensor_yaml(cfg, 640, 480)
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "752",
            "--image-height", "480",
            "--camera-config", cfg,
            "--sensor-id", "cam0",
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] N-C: mismatch expected exit 1, got " +
                  str(r.returncode), file=sys.stderr)
            return 1
        combined = r.stderr + r.stdout
        if "(arguments)" not in combined:
            print("[fail] N-C: mismatch should mention (arguments)",
                  file=sys.stderr)
            return 1
        if "camera-config" not in combined and "mismatch" not in combined.lower() \
                and "match" not in combined.lower():
            print("[fail] N-C: mismatch wording unclear", file=sys.stderr)
            return 1
    print("[ok] N-C: dimension mismatch with --camera-config → exit 1")

    # N-D. Neither dimensions nor config → exit 1; message mentions --camera-config.
    with tempfile.TemporaryDirectory() as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] N-D: no dimensions expected exit 1, got " +
                  str(r.returncode), file=sys.stderr)
            return 1
        if "camera-config" not in (r.stderr + r.stdout):
            print("[fail] N-D: no dimensions should mention --camera-config",
                  file=sys.stderr)
            return 1
    print("[ok] N-D: neither dimensions nor config → exit 1")

    # N-E. Partial explicit dimension (--image-width only, no config) → exit 1.
    with tempfile.TemporaryDirectory() as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] N-E: partial width expected exit 1, got " +
                  str(r.returncode), file=sys.stderr)
            return 1
        if "(arguments)" not in (r.stderr + r.stdout):
            print("[fail] N-E: partial width should mention (arguments)",
                  file=sys.stderr)
            return 1
    print("[ok] N-E: partial --image-width only → exit 1")

    # N-F. Partial explicit dimension with --camera-config → exit 1.
    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_part_cfg_") as cfg_dir, \
         tempfile.TemporaryDirectory(prefix="mscal_cam_cal_partout_") as out:
        cfg = os.path.join(cfg_dir, "sensor.yaml")
        write_sensor_yaml(cfg, 640, 480)
        r = run_cli(cli, [
            "--observations", obs,
            "--image-width", "640",
            "--camera-config", cfg,
            "--out", out,
        ])
        if r.returncode != 1:
            print("[fail] N-F: partial width + config expected exit 1, got " +
                  str(r.returncode), file=sys.stderr)
            return 1
        if "(arguments)" not in (r.stderr + r.stdout):
            print("[fail] N-F: partial + config should mention (arguments)",
                  file=sys.stderr)
            return 1
    print("[ok] N-F: partial --image-width + --camera-config → exit 1")

    # N-G. Missing camera config file → exit 2 with (dataset) wording.
    with tempfile.TemporaryDirectory() as out:
        r = run_cli(cli, [
            "--observations", obs,
            "--camera-config", "/nonexistent/mscal_sensor.yaml",
            "--out", out,
        ])
        if r.returncode != 2:
            print("[fail] N-G: missing config expected exit 2, got " +
                  str(r.returncode), file=sys.stderr)
            return 1
        combined = r.stderr + r.stdout
        if "(dataset)" not in combined:
            print("[fail] N-G: missing config should mention (dataset)",
                  file=sys.stderr)
            return 1
        if "camera config" not in combined.lower():
            print("[fail] N-G: missing config should mention camera config",
                  file=sys.stderr)
            return 1
        if "file not found" not in combined.lower() and \
                "not found" not in combined.lower():
            print("[fail] N-G: missing config should mention file not found",
                  file=sys.stderr)
            return 1
    print("[ok] N-G: missing --camera-config file → exit 2 (dataset)")

    # N-H. Invalid camera config content → exit 2.
    def run_invalid_config(label, content, out_dir):
        cfg = os.path.join(out_dir, "sensor.yaml")
        with open(cfg, "w") as f:
            f.write(content)
        r = run_cli(cli, [
            "--observations", obs,
            "--camera-config", cfg,
            "--out", out_dir,
        ])
        if r.returncode != 2:
            print("[fail] N-H %s: expected exit 2, got %d" %
                  (label, r.returncode), file=sys.stderr)
            return False
        if "(dataset)" not in (r.stderr + r.stdout):
            print("[fail] N-H %s: should mention (dataset)" % label,
                  file=sys.stderr)
            return False
        return True

    with tempfile.TemporaryDirectory(prefix="mscal_cam_cal_invcfg_") as out:
        if not run_invalid_config("missing resolution",
                                  "camera_model: pinhole\n", out):
            return 1
        if not run_invalid_config("wrong sequence length",
                                  "resolution: [640]\n", out):
            return 1
        if not run_invalid_config("zero width",
                                  "resolution: [0, 480]\n", out):
            return 1
        if not run_invalid_config("negative height",
                                  "resolution: [640, -1]\n", out):
            return 1
        if not run_invalid_config("non-numeric resolution",
                                  "resolution: [wide, tall]\n", out):
            return 1
    print("[ok] N-H: invalid --camera-config content → exit 2 (dataset)")

    print("[pass] e2e_camera_calibrate")
    return 0


if __name__ == "__main__":
    sys.exit(main())
