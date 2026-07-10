#!/usr/bin/env python3
"""E2E: M6j7 global visual polish pass.

Validates:
  - shared visual helpers exist (draw_badge, draw_action_button,
    draw_primary_action_button, draw_value_ellipsized, use_narrow_layout)
  - status badges carry readable text (pill badge draws the status word)
  - stepper presentation is font-safe ASCII ("[x] 1 ..." / "[ ] 2 ...")
  - glyph policy: no out-of-range glyphs (ellipsis, arrows, check marks,
    circles, em dashes) on string-literal lines in GUI sources - the ImGui
    default font renders them as "?"
  - stale M5f View-menu placeholders are gone
  - sidebar has hover/active feedback and a version footer
  - every main page has a deterministic narrow-layout fallback
  - M6j4 navigation invariants hold (active_mode single source of truth,
    one-shot pending_mode, no tab bar / docking)
  - M6j6 path pickers remain intact (Browse..., Use Default, normalization)
  - --window-size / --start-page / --screenshot inspection args exist
  - headless smoke still works
  - wave doc records the polish pass
"""

import os
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# Glyphs outside the ImGui default font range (Basic Latin + Latin-1).
BAD_GLYPHS = ["…", "→", "✓", "○", "—"]
BAD_ESCAPES = ["\\xe2\\x80\\xa6", "\\xe2\\x86\\x92", "\\xe2\\x9c\\x93",
               "\\xe2\\x97\\x8b", "\\xe2\\x80\\x94"]


def find_file(*relpath):
    return os.path.join(REPO, *relpath)


def read_file(*relpath):
    path = find_file(*relpath)
    if not os.path.isfile(path):
        return ""
    with open(path, encoding="utf-8", errors="replace") as f:
        return f.read()


def find_gui_binary():
    candidate = os.path.join(REPO, "build", "desktop-dev", "apps",
                             "mscal_gui", "mscal-gui")
    return candidate if os.path.isfile(candidate) else None


def check_needle(label, content, needle):
    if needle not in content:
        print(f"[fail] {label}: missing '{needle}'", file=sys.stderr)
        return False
    return True


def check_absent(label, content, needle):
    if needle in content:
        print(f"[fail] {label}: should not contain '{needle}'",
              file=sys.stderr)
        return False
    return True


def check_shared_helpers():
    ok = True
    hpp = read_file("gui", "workbench", "ui_util.hpp")
    cpp = read_file("gui", "workbench", "ui_util.cpp")

    for needle in ["draw_badge", "use_narrow_layout", "draw_action_button",
                   "draw_primary_action_button", "draw_value_ellipsized"]:
        if not check_needle("ui_util.hpp", hpp, needle):
            ok = False

    for needle in [
        "AddRectFilled",           # pill badge background
        "draw_status_badge",
        "[%s] %d %s",              # ASCII stepper item
        "Browse...",               # font-safe Browse label (M6j6 row)
        "disabled_reason",
        "SetTooltip",
    ]:
        if not check_needle("ui_util.cpp", cpp, needle):
            ok = False

    return ok


def check_glyph_policy():
    # Any source line containing a double quote (i.e. potentially a string
    # literal) must not carry out-of-range glyphs, raw or escaped.
    ok = True
    roots = [os.path.join(REPO, "gui", "workbench"),
             os.path.join(REPO, "apps", "mscal_gui")]
    for root in roots:
        for name in sorted(os.listdir(root)):
            if not (name.endswith(".cpp") or name.endswith(".hpp")):
                continue
            path = os.path.join(root, name)
            with open(path, encoding="utf-8", errors="replace") as f:
                for lineno, line in enumerate(f, 1):
                    if '"' not in line:
                        continue
                    for bad in BAD_GLYPHS + BAD_ESCAPES:
                        if bad in line:
                            print(f"[fail] glyph policy: {name}:{lineno} "
                                  f"contains {bad!r} on a string line",
                                  file=sys.stderr)
                            ok = False
    return ok


def check_shell():
    ok = True
    shell = read_file("gui", "workbench", "workbench_shell.cpp")

    # Stale M5f View-menu placeholders removed.
    for needle in ['BeginMenu("View")', "Welcome / Artifact Summary",
                   "Sessions / Artifacts"]:
        if not check_absent("workbench_shell.cpp", shell, needle):
            ok = False

    # Sidebar feedback, footer, and narrow fallback.
    for needle in [
        "ImGuiCol_HeaderHovered",
        "ImGuiCol_HeaderActive",
        "ImGuiStyleVar_SelectableTextAlign",
        "MSCAL_VERSION_STRING",
        "use_narrow_layout",
        "draw_action_button",
    ]:
        if not check_needle("workbench_shell.cpp", shell, needle):
            ok = False

    # M6j4 navigation invariants unchanged.
    for needle in ["pending_mode.reset()", "active_mode"]:
        if not check_needle("workbench_shell.cpp", shell, needle):
            ok = False
    for needle in ["BeginTabBar", "ImGuiTabItemFlags_SetSelected",
                   "DockSpaceOverViewport"]:
        if not check_absent("workbench_shell.cpp", shell, needle):
            ok = False

    return ok


def check_pages():
    ok = True
    for fname, needles in [
        ("camera_data_source_panel.cpp",
         ["use_narrow_layout", "draw_action_button", "draw_value_ellipsized",
          "draw_path_picker_row"]),
        ("imu_raw_preview.cpp",
         ["use_narrow_layout", "draw_action_button"]),
        ("unified_workflow_summary.cpp",
         ["use_narrow_layout", "draw_badge", "draw_primary_action_button"]),
        ("imu_calibration_execution.cpp",
         ["draw_value_ellipsized"]),
        ("camera_target_observation_panel.cpp",
         ["draw_action_button"]),
        ("imu_allan_curve_preview.cpp",
         ["draw_action_button"]),
    ]:
        content = read_file("gui", "workbench", fname)
        for needle in needles:
            if not check_needle(fname, content, needle):
                ok = False
    return ok


def check_main_and_capture():
    ok = True
    main_cpp = read_file("apps", "mscal_gui", "main.cpp")
    for needle in ["--window-size", "--start-page", "--screenshot",
                   "save_rgb_frame_png", "IniFilename = nullptr",
                   "DisabledAlpha"]:
        if not check_needle("main.cpp", main_cpp, needle):
            ok = False
    if not check_absent("main.cpp", main_cpp,
                        "ImGuiConfigFlags_DockingEnable"):
        ok = False

    capture = read_file("gui", "workbench", "frame_capture.cpp")
    if not check_needle("frame_capture.cpp", capture, "save_rgb_frame_png"):
        ok = False
    return ok


def check_docs():
    ok = True
    doc = read_file("docs", "manual_validation", "runs",
                    "m6j7_global_visual_polish.md")
    for needle in ["M6j7", "badge", "narrow", "stepper", "glyph",
                   "View menu", "screenshot"]:
        if not check_needle("m6j7_global_visual_polish.md", doc, needle):
            ok = False
    return ok


def check_headless_smoke(gui):
    try:
        proc = subprocess.run([gui, "--smoke-exit"], stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, timeout=60)
    except subprocess.TimeoutExpired:
        print("[fail] --smoke-exit timed out", file=sys.stderr)
        return False
    if proc.returncode != 0:
        print(f"[fail] --smoke-exit exit {proc.returncode}", file=sys.stderr)
        return False
    return True


def main():
    ok = True
    for step in [check_shared_helpers, check_glyph_policy, check_shell,
                 check_pages, check_main_and_capture, check_docs]:
        if not step():
            ok = False

    gui = find_gui_binary()
    if gui is None:
        print("[skip] mscal-gui binary not found (headless smoke skipped)",
              file=sys.stderr)
    else:
        if not check_headless_smoke(gui):
            ok = False

    if ok:
        print("[pass] e2e_native_gui_visual_polish")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
