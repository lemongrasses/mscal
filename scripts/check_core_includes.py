#!/usr/bin/env python3
"""check_core_includes.py — enforce the mscal_core public-header boundary.

mscal_core MUST stay permissive-license-friendly and free of third-party
types in its public API. This script statically scans every header under
``core/include/mscal/`` and fails if it includes any of the banned roots
listed below.

Usage:
    python3 scripts/check_core_includes.py [--root <repo_root>]

Exits with code 0 on success, 1 on any violation, 2 on usage errors.

This script intentionally has no third-party dependencies and only uses
the Python 3.6+ standard library so it can run anywhere the repo can be
cloned, including CI environments that haven't installed mscal's
build-time deps yet.

The script is wired into the build by ``tests/CMakeLists.txt`` as a ctest
test named ``core_include_boundary``. Any violation fails the build.
"""

import argparse
import os
import re
import sys
from typing import Iterable, List, Tuple

# (regex pattern matching the included header, human-readable origin name)
# The regex is applied to the include path between < > or " ".
BANNED_INCLUDE_PATTERNS: List[Tuple[str, str]] = [
    (r"^opencv2/.*",                    "OpenCV"),
    (r"^opencv4/.*",                    "OpenCV"),
    (r"^cv\.h$",                        "OpenCV (legacy)"),
    (r"^ceres/.*",                      "Ceres"),
    (r"^yaml-cpp/.*",                   "yaml-cpp"),
    (r"^yaml\.h$",                      "yaml (any)"),
    (r"^apriltag.*\.h$",                "AprilTag (AprilRobotics)"),
    (r"^apriltag/.*",                   "AprilTag (AprilRobotics)"),
    (r"^image_u8\.h$",                  "AprilTag (image_u8)"),
    (r"^common/image_u8\.h$",           "AprilTag (image_u8)"),
    (r"^ethz_apriltag2/.*",             "Kalibr ETH apriltag2"),
    (r"^kalibr/.*",                     "Kalibr"),
    (r"^aslam/.*",                      "ASLAM"),
    (r"^sm/.*",                         "Schweizer-Messer"),
    (r"^sophus/.*",                     "Sophus"),
    (r"^ros/.*",                        "ROS1"),
    (r"^rclcpp/.*",                     "ROS2 (rclcpp)"),
    (r"^rclpy/.*",                      "ROS2 (rclpy)"),
    (r"^sensor_msgs/.*",                "ROS sensor_msgs"),
    (r"^geometry_msgs/.*",              "ROS geometry_msgs"),
    (r"^pcl/.*",                        "PCL"),
    (r"^imgui.*\.h$",                   "ImGui"),
    (r"^implot.*\.h$",                  "ImPlot"),
    (r"^GLFW/.*",                       "GLFW"),
    (r"^glfw3\.h$",                     "GLFW"),
    # Note: yaml-cpp is allowed in core/src/io/, NEVER in core/include/.
]

INCLUDE_RE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]')

DEFAULT_TARGET_DIR = os.path.join("core", "include", "mscal")
ALLOWED_HEADER_SUFFIXES = (".h", ".hh", ".hpp", ".hxx", ".inl")


def find_headers(root: str) -> Iterable[str]:
    for dirpath, _dirnames, filenames in os.walk(root):
        for filename in filenames:
            if filename.endswith(ALLOWED_HEADER_SUFFIXES):
                yield os.path.join(dirpath, filename)


def check_file(path: str) -> List[Tuple[int, str, str]]:
    """Return a list of (line_no, included_path, origin_label) violations."""
    violations: List[Tuple[int, str, str]] = []
    try:
        with open(path, "r", encoding="utf-8") as f:
            for line_no, line in enumerate(f, start=1):
                m = INCLUDE_RE.match(line)
                if not m:
                    continue
                inc = m.group(1)
                for pattern, label in BANNED_INCLUDE_PATTERNS:
                    if re.match(pattern, inc):
                        violations.append((line_no, inc, label))
                        break
    except OSError as e:
        print("ERROR: cannot read {}: {}".format(path, e), file=sys.stderr)
    return violations


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Enforce mscal_core public-header boundary.")
    parser.add_argument(
        "--root", default=os.getcwd(),
        help="Repository root (default: current working directory).")
    parser.add_argument(
        "--target", default=DEFAULT_TARGET_DIR,
        help="Directory to scan, relative to root (default: %(default)s).")
    parser.add_argument(
        "--strict", action="store_true",
        help="Fail if zero headers were scanned (Wave 0b+ requirement).")
    args = parser.parse_args()

    scan_root = os.path.join(args.root, args.target)
    if not os.path.isdir(scan_root):
        if args.strict:
            print("[boundary] FAIL --strict: target directory {} does not exist."
                  .format(scan_root), file=sys.stderr)
            return 1
        # Pre-Wave 0b tolerance: nothing to scan yet.
        print("[boundary] target directory {} does not exist; nothing to scan."
              .format(scan_root))
        return 0

    headers = sorted(find_headers(scan_root))
    if args.strict and not headers:
        print("[boundary] FAIL --strict: zero headers found under {}."
              .format(args.target), file=sys.stderr)
        return 1
    total_violations = 0
    for header in headers:
        violations = check_file(header)
        for line_no, inc, label in violations:
            rel = os.path.relpath(header, args.root)
            print("[boundary] FAIL {}:{}: bans {} (#include <{}>)"
                  .format(rel, line_no, label, inc))
            total_violations += 1

    if total_violations:
        print("[boundary] {} violation(s) in {} header(s) under {}"
              .format(total_violations, len(headers), args.target),
              file=sys.stderr)
        print("[boundary] mscal_core public headers must NOT include any of: "
              "OpenCV, Ceres, yaml-cpp, AprilTag, Kalibr, ASLAM, Sophus, ROS, "
              "PCL, ImGui, ImPlot, GLFW (see docs/02_architecture_principles.md "
              "section 2 and the plan section 10).", file=sys.stderr)
        return 1

    print("[boundary] OK: scanned {} header(s) under {}, no violations."
          .format(len(headers), args.target))
    return 0


if __name__ == "__main__":
    sys.exit(main())
