#!/usr/bin/env python3
"""Serve the mscal read-only artifact viewer (M5a).

Serves the repository root so the viewer can fetch the sample bundle via HTTP.
Does not run calibration.

  python3 tools/serve_mscal_viewer.py
  python3 tools/serve_mscal_viewer.py --port 8765

Open: http://127.0.0.1:8765/apps/mscal_viewer/
"""

from __future__ import print_function

import argparse
import os
import sys

try:
    from http.server import HTTPServer, SimpleHTTPRequestHandler
except ImportError:
    from SimpleHTTPServer import HTTPServer  # type: ignore
    from SimpleHTTPRequestHandler import SimpleHTTPRequestHandler  # type: ignore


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

    repo_root = os.path.abspath(
        os.path.join(os.path.dirname(__file__), os.pardir)
    )
    os.chdir(repo_root)

    class Handler(SimpleHTTPRequestHandler):
        def log_message(self, fmt, *log_args):
            sys.stderr.write("%s - %s\n" % (self.address_string(), fmt % log_args))

    httpd = HTTPServer((args.bind, args.port), Handler)
    url = "http://%s:%d/apps/mscal_viewer/" % (args.bind, args.port)
    print("mscal viewer: %s" % url)
    print("repo root: %s" % repo_root)
    print("Ctrl+C to stop")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nStopped.")
        return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
