#!/usr/bin/env python3
"""Smoke test for M5a/M5b/M5c static artifact viewer (no browser)."""

import os
import sys
import tempfile


REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

VIEWER_DIR = os.path.join(REPO, "apps", "mscal_viewer")
SAMPLE_DIR = os.path.join(REPO, "examples", "artifacts", "camera_calibrate_minimal")
DOCS = os.path.join(REPO, "docs", "gui_artifact_viewer.md")
SERVE_MOD = os.path.join(REPO, "tools", "serve_mscal_viewer.py")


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
        path = os.path.join(SAMPLE_DIR, name)
        if not os.path.isfile(path):
            errors.append("missing sample: " + path)

    html = read(os.path.join(VIEWER_DIR, "index.html"))
    js = read(os.path.join(VIEWER_DIR, "app.js"))
    docs = read(DOCS)

    for needle in (
        "Artifact bundle summary",
        "Calibration result",
        "Reprojection",
        "Reprojection views",
        "Load sample bundle",
        "Load bundle by directory path",
        "Load directory bundle",
        "input-bundle-dir",
        "filter-frame",
        "filter-max-error",
    ):
        if needle not in html:
            errors.append("index.html missing: " + needle)

    for needle in (
        "camera-calibrate",
        "reprojection_metrics",
        "jsyaml.load",
        "load-camera-calibrate-bundle",
        "loadDirectoryBundle",
        "renderReprojectionViewsTable",
        "applyViewFilters",
        "sortViews",
        "viewTableState",
        "max_error_px",
        "frame_path",
    ):
        if needle not in js:
            errors.append("app.js missing: " + needle)

    if "M5c" not in docs and "reprojection view table" not in docs.lower():
        errors.append("docs missing M5c reprojection table section")

    sample_reproj = read(os.path.join(SAMPLE_DIR, "reprojection_report.yaml"))
    view_blocks = sample_reproj.count("view_index:")
    if view_blocks < 5:
        errors.append(
            "sample reprojection_report needs >=5 views (found %d)" % view_blocks
        )

    if "serve_mscal_viewer.py" not in docs:
        errors.append("docs missing serve command")
    if "load-camera-calibrate-bundle" not in docs:
        errors.append("docs missing API endpoint")
    if "/tmp/mscal_camera_smoke" not in docs:
        errors.append("docs missing allowlist")

    sample_quality = read(os.path.join(SAMPLE_DIR, "quality.yaml"))
    if "status: passed" not in sample_quality:
        errors.append("sample quality.yaml missing status: passed")
    if "reprojection_metrics:" not in sample_quality:
        errors.append("sample quality missing reprojection_metrics")

    sample_result = read(os.path.join(SAMPLE_DIR, "result.yaml"))
    if "mscal.camera_intrinsics.v1" not in sample_result:
        errors.append("sample result schema missing")

    serve_src = read(SERVE_MOD)
    if "load-camera-calibrate-bundle" not in serve_src:
        errors.append("serve script missing API path")

    try:
        serve = load_serve_module()
        rel = "examples/artifacts/camera_calibrate_minimal"
        payload = serve.build_api_payload(rel, REPO)
        if not payload.get("ok"):
            errors.append(
                "API load failed for sample: " + str(payload.get("error"))
            )
        elif "result.yaml" not in payload.get("files", {}):
            errors.append("API sample response missing result.yaml")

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
        empty_payload = serve.build_api_payload(empty_dir, REPO)
        if empty_payload.get("ok"):
            errors.append("API should fail for empty bundle dir")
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
