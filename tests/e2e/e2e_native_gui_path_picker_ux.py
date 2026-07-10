#!/usr/bin/env python3
"""E2E: M6j6 native path picker and path safety UX.

Validates:
  - native file dialog service exists (choose_open_file, choose_save_file,
    choose_folder) with a build-time MSCAL_WITH_NATIVE_FILE_DIALOGS feature
    and a manual-entry fallback stub
  - shared path picker row (draw_path_picker_row) with Browse… and
    Use Default actions and validation status text
  - shared path utilities (expand_user_path, normalize_user_path) prevent a
    literal repo-local "./~" directory
  - YAML and CSV dialog filters are wired to the correct workflow fields
  - default output directories live under /tmp/mscal/<session>/
  - headless smoke arguments still work without opening any dialog
  - wave doc records the M6j6 UX
  - no literal "~" directory exists at the repository root (regression)
"""

import os
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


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
    if os.path.isfile(candidate):
        return candidate
    return None


def check_needle(label, content, needle):
    if needle not in content:
        print(f"[fail] {label}: missing '{needle}'", file=sys.stderr)
        return False
    return True


def check_dialog_service():
    ok = True

    hpp = read_file("gui", "workbench", "native_file_dialog.hpp")
    for needle in [
        "struct FileDialogFilter",
        "struct FileDialogResult",
        "choose_open_file",
        "choose_save_file",
        "choose_folder",
        "native_file_dialogs_available",
        "shutdown_native_file_dialogs",
        "cancelled",
    ]:
        if not check_needle("native_file_dialog.hpp", hpp, needle):
            ok = False

    cpp = read_file("gui", "workbench", "native_file_dialog.cpp")
    for needle in [
        "MSCAL_WITH_NATIVE_FILE_DIALOGS",
        "NFD_Init",
        "NFD_Quit",
        "NFD_OpenDialogU8",
        "NFD_SaveDialogU8",
        "NFD_PickFolderU8",
        "NFD_FreePathU8",
        # Fallback stub keeps the GUI compiling with manual path entry.
        "not available in this build",
    ]:
        if not check_needle("native_file_dialog.cpp", cpp, needle):
            ok = False

    cmake = read_file("gui", "workbench", "CMakeLists.txt")
    for needle in ["MSCAL_WITH_NATIVE_FILE_DIALOGS", "nfd::nfd",
                   "native_file_dialog.cpp"]:
        if not check_needle("gui/workbench/CMakeLists.txt", cmake, needle):
            ok = False

    vcpkg = read_file("vcpkg.json")
    if not check_needle("vcpkg.json", vcpkg, "nativefiledialog-extended"):
        ok = False

    return ok


def check_path_picker_row():
    ok = True

    hpp = read_file("gui", "workbench", "ui_util.hpp")
    for needle in [
        "PathPickerMode",
        "PathPickerOptions",
        "draw_path_picker_row",
        "normalized_picker_path",
        "sanitize_session_component",
        "default_session_output_dir",
        "show_use_default",
        "require_existing",
    ]:
        if not check_needle("ui_util.hpp", hpp, needle):
            ok = False

    cpp = read_file("gui", "workbench", "ui_util.cpp")
    for needle in [
        "Browse...",                   # font-safe Browse label (M6j7)
        "Use Default",
        "File found",
        "Folder found",
        "Will be created",
        "Missing",
        "Wrong file type",
        "Permission error",
        "/tmp/mscal/",
        "mscal_gui_session",
        "expand_user_path",
    ]:
        if not check_needle("ui_util.cpp", cpp, needle):
            ok = False

    return ok


def check_path_utils():
    ok = True

    hpp = read_file("core", "include", "mscal", "io", "path_utils.hpp")
    for needle in ["expand_user_path", "normalize_user_path",
                   "lexically_normal"]:
        if not check_needle("path_utils.hpp", hpp, needle):
            ok = False

    cpp = read_file("core", "src", "io", "path_utils.cpp")
    for needle in ["HOME", "lexically_normal", "wants_home_expansion"]:
        if not check_needle("path_utils.cpp", cpp, needle):
            ok = False

    unit = read_file("tests", "unit", "test_path_utils.cpp")
    for needle in [
        "test_tilde_expands_to_home",
        "test_embedded_tilde_not_expanded",
        "test_no_repo_local_tilde_directory",
        "test_normalize_preserves_nonexisting_output_path",
    ]:
        if not check_needle("test_path_utils.cpp", unit, needle):
            ok = False

    return ok


def check_workflow_wiring():
    ok = True

    # Camera workflow: dataset folder, YAML config pickers, output folders.
    for fname, needles in [
        ("camera_data_source_panel.cpp",
         ["PathPickerMode::SelectFolder", "draw_path_picker_row",
          "normalized_picker_path"]),
        ("camera_workflow_config.cpp",
         ["PathPickerMode::OpenFile", "yaml,yml"]),
        ("camera_detector_execution.cpp",
         ["PathPickerMode::SelectFolder", "camera/detect",
          "normalized_picker_path"]),
        ("camera_target_observation_panel.cpp",
         ["PathPickerMode::OpenFile", "yaml,yml"]),
        ("camera_calibration_run.cpp",
         ["PathPickerMode::OpenFile", "PathPickerMode::SelectFolder",
          "camera/selected", "camera/calibration", "normalized_picker_path"]),
        # IMU workflow: CSV open dialogs and output folder choosers.
        ("imu_raw_preview.cpp",
         ["PathPickerMode::OpenFile", '{"CSV", "csv"}']),
        ("imu_calibration_execution.cpp",
         ["PathPickerMode::OpenFile", '{"CSV", "csv"}', "imu/calibration",
          "normalized_picker_path"]),
        ("imu_allan_curve_preview.cpp",
         ["PathPickerMode::SelectFolder", "normalized_picker_path"]),
        # Artifact Review + sessions: folder or artifacts.yaml, session
        # open/save dialogs.
        ("workbench_shell.cpp",
         ["PathPickerMode::SelectFolder", "Open artifacts.yaml",
          "PathPickerMode::OpenFile", "PathPickerMode::SaveFile",
          "mscal-session.yaml", "workbench_session_name"]),
        # Reports / Export: unified export folder chooser + default.
        ("unified_workflow_summary.cpp",
         ["PathPickerMode::SelectFolder", "unified-report",
          "normalized_picker_path"]),
    ]:
        content = read_file("gui", "workbench", fname)
        for needle in needles:
            if not check_needle(fname, content, needle):
                ok = False

    return ok


def check_docs():
    ok = True

    wave_doc = read_file("docs", "manual_validation", "runs",
                         "m6j6_native_path_picker_ux.md")
    for needle in [
        "M6j6",
        "nativefiledialog-extended",
        "Browse",
        "Use Default",
        "~",
        "headless",
    ]:
        if not check_needle("m6j6_native_path_picker_ux.md", wave_doc, needle):
            ok = False

    gui_doc = read_file("docs", "native_gui_workbench.md")
    for needle in ["Browse", "native file", "~"]:
        if not check_needle("native_gui_workbench.md", gui_doc, needle):
            ok = False

    return ok


def check_no_repo_tilde_dir():
    # Regression tripwire for the original bug: a literal "~" entry must
    # never exist at the repository root.
    if os.path.lexists(os.path.join(REPO, "~")):
        print("[fail] literal '~' entry exists at repository root",
              file=sys.stderr)
        return False
    return True


def run_smoke(gui, args, timeout=60):
    label = " ".join(args)
    try:
        proc = subprocess.run(
            [gui] + args,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout,
        )
    except subprocess.TimeoutExpired:
        print(f"[fail] smoke '{label}': timed out (dialog blocking?)",
              file=sys.stderr)
        return False
    if proc.returncode != 0:
        print(f"[fail] smoke '{label}': exit {proc.returncode}\n"
              f"{proc.stdout.decode(errors='replace')}", file=sys.stderr)
        return False
    return True


def check_headless_smokes(gui):
    # Headless smoke arguments must keep working without any native dialog
    # opening (a dialog would block until the timeout).
    ok = True
    if not run_smoke(gui, ["--smoke-exit"]):
        ok = False

    sample = os.path.join(REPO, "examples", "artifacts",
                          "camera_calibrate_minimal")
    sample_yaml = os.path.join(sample, "artifacts.yaml")
    if os.path.isfile(sample_yaml):
        if not run_smoke(gui, ["--open-artifacts", sample,
                               "--smoke-exit-after-load"]):
            ok = False
    return ok


def main():
    ok = True

    for step in [check_dialog_service, check_path_picker_row,
                 check_path_utils, check_workflow_wiring, check_docs,
                 check_no_repo_tilde_dir]:
        if not step():
            ok = False

    gui = find_gui_binary()
    if gui is None:
        print("[skip] mscal-gui binary not found (headless smoke skipped)",
              file=sys.stderr)
    else:
        if not check_headless_smokes(gui):
            ok = False

    if ok:
        print("[pass] e2e_native_gui_path_picker_ux")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
