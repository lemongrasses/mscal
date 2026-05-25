#!/usr/bin/env python3
"""Smoke test for M5f native GUI workbench skeleton (no display)."""

import os
import sys


REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

GUI_APP_DIR = os.path.join(REPO, "apps", "mscal_gui")
WORKBENCH_DIR = os.path.join(REPO, "gui", "workbench")
NATIVE_DOC = os.path.join(REPO, "docs", "native_gui_workbench.md")
VIEWER_DOC = os.path.join(REPO, "docs", "gui_artifact_viewer.md")
ROOT_CMAKE = os.path.join(REPO, "CMakeLists.txt")
GUI_CMAKE = os.path.join(REPO, "apps", "mscal_gui", "CMakeLists.txt")


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def main():
    errors = []

    for path in (
        os.path.join(GUI_APP_DIR, "main.cpp"),
        os.path.join(GUI_APP_DIR, "CMakeLists.txt"),
        os.path.join(WORKBENCH_DIR, "workbench_shell.cpp"),
        os.path.join(WORKBENCH_DIR, "workbench_shell.hpp"),
        os.path.join(WORKBENCH_DIR, "CMakeLists.txt"),
        NATIVE_DOC,
    ):
        if not os.path.isfile(path):
            errors.append("missing: " + path)

    main_src = read(os.path.join(GUI_APP_DIR, "main.cpp"))
    shell_src = read(os.path.join(WORKBENCH_DIR, "workbench_shell.cpp"))
    native_doc = read(NATIVE_DOC)
    viewer_doc = read(VIEWER_DOC)
    root_cmake = read(ROOT_CMAKE)
    gui_cmake = read(GUI_CMAKE)

    for needle in (
        "mscal Workbench",
        "workbench::render_frame",
        "workbench::initialize",
    ):
        if needle not in main_src:
            errors.append("main.cpp missing: " + needle)

    for needle in (
        "Sessions / Artifacts",
        "Welcome / Artifact Summary",
        "BeginMainMenuBar",
        "Ready",
        "File",
        "Help",
    ):
        if needle not in shell_src:
            errors.append("workbench_shell.cpp missing: " + needle)

    if "apps/mscal_viewer" not in native_doc:
        errors.append("native_gui_workbench.md should mention JS viewer")
    if "MSCAL_WITH_GUI" not in native_doc:
        errors.append("native doc missing MSCAL_WITH_GUI")
    if "desktop-dev" not in native_doc:
        errors.append("native doc missing desktop-dev preset")

    if "long-term" not in viewer_doc.lower() and "native" not in viewer_doc.lower():
        errors.append("viewer doc should reference native GUI")

    if "MSCAL_WITH_GUI" not in root_cmake:
        errors.append("root CMake missing MSCAL_WITH_GUI gate")
    if "mscal::gui::workbench" not in gui_cmake:
        errors.append("mscal_gui CMake should link workbench")

    if "mscal_core" in shell_src and "include" in shell_src:
        pass  # workbench may link core; must not add GUI to core headers

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_native_gui_skeleton")
    return 0


if __name__ == "__main__":
    sys.exit(main())
