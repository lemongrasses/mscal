#!/usr/bin/env python3
"""Serve the mscal read-only artifact viewer (M5a/M5b).

Serves the repository root and exposes a local-only API to load
camera-calibrate artifact bundles by directory path.

  python3 tools/serve_mscal_viewer.py
  python3 tools/serve_mscal_viewer.py --port 8765

Open: http://127.0.0.1:8765/apps/mscal_viewer/
"""

from __future__ import print_function

import argparse
import json
import os
import sys

try:
    from http.server import HTTPServer, SimpleHTTPRequestHandler
    from urllib.parse import parse_qs, urlparse
except ImportError:
    from BaseHTTPServer import HTTPServer  # type: ignore
    from SimpleHTTPServer import SimpleHTTPRequestHandler  # type: ignore
    from urlparse import parse_qs, urlparse  # type: ignore


BUNDLE_FILE_NAMES = (
    "artifacts.yaml",
    "result.yaml",
    "quality.yaml",
    "reprojection_report.yaml",
)

API_PATH = "/api/load-camera-calibrate-bundle"


def get_repo_root():
    return os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir))


def get_allowlist_roots(repo_root):
    return [
        os.path.join(repo_root, "examples", "artifacts"),
        "/tmp/mscal_camera_smoke",
    ]


def _is_under(child, parent):
    child_real = os.path.realpath(child)
    parent_real = os.path.realpath(parent)
    if child_real == parent_real:
        return True
    return child_real.startswith(parent_real + os.sep)


def resolve_bundle_directory(path_str, repo_root=None):
    """Resolve and validate a bundle directory path against allowlisted roots."""
    if repo_root is None:
        repo_root = get_repo_root()
    if not path_str or not str(path_str).strip():
        raise ValueError("directory path is required")

    raw = str(path_str).strip()
    if os.path.isabs(raw):
        candidate = os.path.realpath(raw)
    else:
        candidate = os.path.realpath(os.path.join(repo_root, raw))

    allowed = False
    for root in get_allowlist_roots(repo_root):
        if _is_under(candidate, root):
            allowed = True
            break
    if not allowed:
        raise ValueError(
            "path is outside allowlisted roots (examples/artifacts/ or "
            "/tmp/mscal_camera_smoke/)"
        )
    if not os.path.isdir(candidate):
        raise ValueError("not a directory: " + candidate)
    return candidate


def load_camera_calibrate_bundle(directory):
    """Read the four production YAML files from directory."""
    missing = []
    warnings = []
    files = {}
    for name in BUNDLE_FILE_NAMES:
        path = os.path.join(directory, name)
        if not os.path.isfile(path):
            missing.append(name)
            continue
        try:
            with open(path, encoding="utf-8") as handle:
                files[name] = handle.read()
        except OSError as exc:
            return {
                "ok": False,
                "error": "failed to read " + name + ": " + str(exc),
                "directory": directory,
                "missing": missing,
                "warnings": warnings,
            }

    if missing:
        return {
            "ok": False,
            "error": "missing required bundle files",
            "directory": directory,
            "missing": missing,
            "warnings": warnings,
        }

    return {
        "ok": True,
        "bundle_type": "camera-calibrate",
        "directory": directory,
        "files": files,
        "missing": [],
        "warnings": warnings,
    }


def build_api_payload(path_str, repo_root=None):
    if repo_root is None:
        repo_root = get_repo_root()
    try:
        directory = resolve_bundle_directory(path_str, repo_root)
        return load_camera_calibrate_bundle(directory)
    except ValueError as exc:
        return {
            "ok": False,
            "error": str(exc),
            "directory": path_str,
            "missing": [],
            "warnings": [],
        }


def _write_json(handler, status_code, payload):
    body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    handler.send_response(status_code)
    handler.send_header("Content-Type", "application/json; charset=utf-8")
    handler.send_header("Content-Length", str(len(body)))
    handler.end_headers()
    handler.wfile.write(body)


def make_handler(repo_root):
    class Handler(SimpleHTTPRequestHandler):
        def log_message(self, fmt, *log_args):
            sys.stderr.write(
                "%s - %s\n" % (self.address_string(), fmt % log_args)
            )

        def do_GET(self):
            parsed = urlparse(self.path)
            if parsed.path == API_PATH:
                query = parse_qs(parsed.query)
                dir_vals = query.get("dir", [])
                dir_arg = dir_vals[0] if dir_vals else ""
                payload = build_api_payload(dir_arg, repo_root)
                code = 200 if payload.get("ok") else 400
                _write_json(self, code, payload)
                return
            return SimpleHTTPRequestHandler.do_GET(self)

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--port", type=int, default=8765, help="TCP port (default: 8765)"
    )
    parser.add_argument(
        "--bind",
        default="127.0.0.1",
        help="Bind address (default: 127.0.0.1)",
    )
    args = parser.parse_args()

    repo_root = get_repo_root()
    os.chdir(repo_root)

    httpd = HTTPServer((args.bind, args.port), make_handler(repo_root))
    url = "http://%s:%d/apps/mscal_viewer/" % (args.bind, args.port)
    print("mscal viewer: %s" % url)
    print("repo root: %s" % repo_root)
    print(
        "API: http://%s:%d%s?dir=<path>" % (args.bind, args.port, API_PATH)
    )
    print("Allowlisted roots:")
    for root in get_allowlist_roots(repo_root):
        print("  - %s" % root)
    print("Ctrl+C to stop")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nStopped.")
        return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
