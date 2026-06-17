#!/usr/bin/env python3
"""Docs/script presence check for developer environment baseline (M6env1)."""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
ENV_DOC = os.path.join(REPO, "docs", "developer_environment.md")
CHECK_ENV = os.path.join(REPO, "scripts", "check_env.sh")
BOOTSTRAP = os.path.join(REPO, "scripts", "bootstrap_ubuntu22.sh")


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def main():
    errors = []

    if not os.path.isfile(ENV_DOC):
        errors.append("missing docs/developer_environment.md")
    else:
        doc = read(ENV_DOC)
        for needle in (
            "CMake >= 3.23",
            "Ninja",
            "Eigen",
            "yaml-cpp",
            "OpenCV",
            "system-deps",
            "check_env.sh",
            "bootstrap_ubuntu22.sh",
            "Do not downgrade CMakePresets.json",
        ):
            if needle not in doc:
                errors.append("developer_environment.md missing: " + needle)

    if not os.path.isfile(CHECK_ENV):
        errors.append("missing scripts/check_env.sh")
    else:
        check_env = read(CHECK_ENV)
        for needle in ("3.23", "CMakePresets", "eigen", "yaml-cpp"):
            if needle not in check_env:
                errors.append("check_env.sh missing: " + needle)

    if not os.path.isfile(BOOTSTRAP):
        errors.append("missing scripts/bootstrap_ubuntu22.sh")
    else:
        bootstrap = read(BOOTSTRAP)
        for needle in (
            "kitware",
            "cmake",
            "libeigen3-dev",
            "libyaml-cpp-dev",
        ):
            if needle not in bootstrap:
                errors.append("bootstrap_ubuntu22.sh missing: " + needle)

    for e in errors:
        print("[fail] " + e, file=sys.stderr)
    if errors:
        return 1

    print("[pass] e2e_developer_environment_baseline")
    return 0


if __name__ == "__main__":
    sys.exit(main())
