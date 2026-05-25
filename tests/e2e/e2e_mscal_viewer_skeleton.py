#!/usr/bin/env python3
"""Smoke test for M5a–M5d static artifact viewer (no browser)."""

import os
import sys
import tempfile


REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

VIEWER_DIR = os.path.join(REPO, "apps", "mscal_viewer")
CAMERA_SAMPLE_DIR = os.path.join(REPO, "examples", "artifacts", "camera_calibrate_minimal")
IMU_SAMPLE_DIR = os.path.join(REPO, "examples", "artifacts", "imu_calibrate_minimal")
DOCS = os.path.join(REPO, "docs", "gui_artifact_viewer.md")
SERVE_MOD = os.path.join(REPO, "tools", "serve_mscal_viewer.py")

IMU_FILES = (
    "artifacts.yaml",
    "result.yaml",
    "quality.yaml",
    "diagnostics.yaml",
    "allan_curve.csv",
    "allan_noise_summary.csv",
)


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def load_serve_module():
    import importlib.util

    spec = importlib.util.spec_from_file_location("serve_mscal_viewer", SERVE_MOD)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main():
    errors = []

    for name in (
        "index.html",
        "app.css",
        "app.js",
        os.path.join("vendor", "js-yaml.min.js"),
    ):
        path = os.path.join(VIEWER_DIR, name)
        if not os.path.isfile(path):
            errors.append("missing viewer file: " + path)

    for name in (
        "artifacts.yaml",
        "result.yaml",
        "quality.yaml",
        "reprojection_report.yaml",
    ):
        path = os.path.join(CAMERA_SAMPLE_DIR, name)
        if not os.path.isfile(path):
            errors.append("missing camera sample: " + path)

    for name in IMU_FILES:
        path = os.path.join(IMU_SAMPLE_DIR, name)
        if not os.path.isfile(path):
            errors.append("missing imu sample: " + path)

    html = read(os.path.join(VIEWER_DIR, "index.html"))
    js = read(os.path.join(VIEWER_DIR, "app.js"))
    docs = read(DOCS)

    for needle in (
        "Artifact bundle summary",
        "Calibration result (camera)",
        "Reprojection views",
        "Load camera sample bundle",
        "Load IMU sample bundle",
        "IMU calibration result",
        "IMU quality",
        "IMU diagnostics",
        "Allan noise summary",
        "Allan curve table",
        "allan-axis-filter",
        "allan-column-filter",
        "allan-page-prev",
        "allan-page-next",
        "imu-allan-curve-plot",
        "input-bundle-dir",
    ):
        if needle not in html:
            errors.append("index.html missing: " + needle)

    for needle in (
        "camera-calibrate",
        "imu-calibrate",
        "reprojection_metrics",
        "jsyaml.load",
        "load-artifact-bundle",
        "load-camera-calibrate-bundle",
        "renderImuResult",
        "renderImuDiagnostics",
        "parseCsv",
        "computeAllanCurveSummary",
        "renderAllanLogLogPlot",
        "ALLAN_PAGE_SIZE",
        "allan-axis-filter",
        "renderReprojectionViewsTable",
        "applyViewFilters",
    ):
        if needle not in js:
            errors.append("app.js missing: " + needle)

    if "imu-calibrate" not in docs:
        errors.append("docs missing imu-calibrate")
    if "allan_curve.csv" not in docs:
        errors.append("docs missing allan_curve.csv")
    if "load-artifact-bundle" not in docs and "load-imu" not in docs:
        if "/api/load" not in docs:
            errors.append("docs missing API endpoint")

    sample_imu_result = read(os.path.join(IMU_SAMPLE_DIR, "result.yaml"))
    if "mscal.imu_noise.v1" not in sample_imu_result:
        errors.append("imu sample result schema missing")

    sample_curve = read(os.path.join(IMU_SAMPLE_DIR, "allan_curve.csv"))
    curve_rows = max(0, sample_curve.count("\n") - 1)
    if curve_rows < 20:
        errors.append(
            "imu allan_curve.csv needs >=20 data rows (found %d)" % curve_rows
        )
    if "tau_s" not in sample_curve or "gyro_x_adev_rad_per_s" not in sample_curve:
        errors.append("imu allan_curve.csv missing expected columns")

    if "Allan curve table" not in docs:
        errors.append("docs missing Allan curve table section")
    if "log-log" not in docs.lower() and "log log" not in docs.lower():
        errors.append("docs missing log-log plot mention")

    sample_quality = read(os.path.join(CAMERA_SAMPLE_DIR, "quality.yaml"))
    if "status: passed" not in sample_quality:
        errors.append("camera sample quality.yaml missing status: passed")

    sample_reproj = read(os.path.join(CAMERA_SAMPLE_DIR, "reprojection_report.yaml"))
    if sample_reproj.count("view_index:") < 5:
        errors.append("camera sample needs >=5 views for table test")

    serve_src = read(SERVE_MOD)
    if "load-artifact-bundle" not in serve_src:
        errors.append("serve script missing generic API path")
    if "load-camera-calibrate-bundle" not in serve_src:
        errors.append("serve script missing camera API path")
    if "imu-calibrate" not in serve_src:
        errors.append("serve script missing imu bundle type")

    try:
        serve = load_serve_module()
        cam_rel = "examples/artifacts/camera_calibrate_minimal"
        cam_payload = serve.build_camera_api_payload(cam_rel, REPO)
        if not cam_payload.get("ok"):
            errors.append(
                "camera API load failed: " + str(cam_payload.get("error"))
            )
        elif cam_payload.get("bundle_type") != "camera-calibrate":
            errors.append("camera API wrong bundle_type")

        imu_rel = "examples/artifacts/imu_calibrate_minimal"
        imu_payload = serve.build_api_payload(imu_rel, REPO)
        if not imu_payload.get("ok"):
            errors.append(
                "IMU API load failed: " + str(imu_payload.get("error"))
            )
        elif imu_payload.get("bundle_type") != "imu-calibrate":
            errors.append("IMU API wrong bundle_type: " + str(imu_payload.get("bundle_type")))
        elif "allan_curve.csv" not in imu_payload.get("files", {}):
            errors.append("IMU API response missing allan_curve.csv")

        bad = serve.build_api_payload("/etc", REPO)
        if bad.get("ok"):
            errors.append("API should reject /etc")
        if "allowlisted" not in (bad.get("error") or "").lower():
            errors.append("API /etc error message unclear")

        empty_parent = os.path.join(
            serve.get_allowlist_roots(REPO)[1], "_e2e_empty_bundle_test"
        )
        os.makedirs(empty_parent, exist_ok=True)
        empty_dir = tempfile.mkdtemp(prefix="empty_", dir=empty_parent)
        empty_payload = serve.build_camera_api_payload(empty_dir, REPO)
        if empty_payload.get("ok"):
            errors.append("API should fail for empty camera bundle dir")
        if not empty_payload.get("missing"):
            errors.append("API should list missing files for empty dir")
    except Exception as exc:
        errors.append("serve module test failed: " + str(exc))

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_mscal_viewer_skeleton")
    return 0


if __name__ == "__main__":
    sys.exit(main())
