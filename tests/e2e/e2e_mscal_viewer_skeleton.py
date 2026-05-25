#!/usr/bin/env python3
"""Smoke test for M5a static artifact viewer skeleton (no browser)."""

import os
import sys


REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

VIEWER_DIR = os.path.join(REPO, "apps", "mscal_viewer")
SAMPLE_DIR = os.path.join(REPO, "examples", "artifacts", "camera_calibrate_minimal")
DOCS = os.path.join(REPO, "docs", "gui_artifact_viewer.md")


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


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
        "Load sample bundle",
    ):
        if needle not in html:
            errors.append("index.html missing: " + needle)

    for needle in (
        "camera-calibrate",
        "reprojection_metrics",
        "jsyaml.load",
    ):
        if needle not in js:
            errors.append("app.js missing: " + needle)

    if "serve_mscal_viewer.py" not in docs:
        errors.append("docs missing serve command")

    sample_quality = read(os.path.join(SAMPLE_DIR, "quality.yaml"))
    if "status: passed" not in sample_quality:
        errors.append("sample quality.yaml missing status: passed")
    if "reprojection_metrics:" not in sample_quality:
        errors.append("sample quality missing reprojection_metrics")

    sample_result = read(os.path.join(SAMPLE_DIR, "result.yaml"))
    if "mscal.camera_intrinsics.v1" not in sample_result:
        errors.append("sample result schema missing")

    serve = read(os.path.join(REPO, "tools", "serve_mscal_viewer.py"))
    if "apps/mscal_viewer" not in serve:
        errors.append("serve script missing viewer path hint")

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_mscal_viewer_skeleton")
    return 0


if __name__ == "__main__":
    sys.exit(main())
