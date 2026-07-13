#!/usr/bin/env python3
"""M6h4a: Native GUI camera detector execution hook presence check.

Validates that:
- camera_detector_execution.hpp defines CameraDetectorExecutionState with all
  required fields.
- camera_detector_execution.cpp contains the detect-targets-debug command
  construction and execution logic.
- camera_target_observation_panel.hpp exposes trigger_load_camera_target_observations.
- The wave doc exists with the expected content.
- Existing headless binary smokes (smoke-exit, camera-load, target-load,
  coverage) still pass.

Note: No detector-execution smoke is added because there are no committed image
fixtures containing a detectable checkerboard target. The implementation is
validated through source/docs presence and build-time correctness.
"""

import os
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

DETECTOR_HEADER = os.path.join(
    REPO, "gui", "workbench", "camera_detector_execution.hpp"
)
DETECTOR_SRC = os.path.join(
    REPO, "gui", "workbench", "camera_detector_execution.cpp"
)
TARGET_OBS_HEADER = os.path.join(
    REPO, "gui", "workbench", "camera_target_observation_panel.hpp"
)
DATA_SOURCE_HEADER = os.path.join(
    REPO, "gui", "workbench", "camera_data_source_panel.hpp"
)
WAVE_DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "m6h4a_gui_detector_execution_hook.md",
)
CHECKERBOARD_OBS = os.path.join(
    REPO,
    "tests",
    "fixtures",
    "target_observations",
    "checkerboard_calibration_synthetic.yaml",
)
APRILGRID_OBS = os.path.join(
    REPO,
    "tests",
    "fixtures",
    "target_observations",
    "aprilgrid_synthetic.yaml",
)
IMAGE_FOLDER_FIXTURE = os.path.join(
    REPO, "tests", "fixtures", "images", "aprilgrid_synthetic"
)
ARTIFACTS_FIXTURE = os.path.join(
    REPO, "examples", "artifacts", "camera_calibrate_minimal"
)

BINARY_CANDIDATES = [
    os.path.join(REPO, "build", "desktop-dev", "apps", "mscal_gui", "mscal-gui"),
    os.path.join(REPO, "build", "Release", "apps", "mscal_gui", "mscal-gui"),
]


def find_binary():
    for b in BINARY_CANDIDATES:
        if os.path.isfile(b) and os.access(b, os.X_OK):
            return b
    return None


def check_needles(path, needles, label):
    if not os.path.isfile(path):
        print(f"FAIL: {label}: file not found: {path}", file=sys.stderr)
        return False
    with open(path, encoding="utf-8", errors="replace") as fh:
        content = fh.read()
    ok = True
    for needle in needles:
        if needle not in content:
            print(
                f"FAIL: {label}: missing '{needle}' in {path}",
                file=sys.stderr,
            )
            ok = False
    return ok


def run_smoke(binary, args, expect_in_stdout):
    result = subprocess.run(
        [binary] + args,
        capture_output=True,
        text=True,
        timeout=30,
    )
    if result.returncode != 0:
        print(
            f"FAIL: binary exited {result.returncode}: {' '.join(args)}\n"
            f"  stdout: {result.stdout.strip()}\n"
            f"  stderr: {result.stderr.strip()}",
            file=sys.stderr,
        )
        return False
    if expect_in_stdout and expect_in_stdout not in result.stdout:
        print(
            f"FAIL: expected '{expect_in_stdout}' in stdout\n"
            f"  stdout: {result.stdout.strip()}",
            file=sys.stderr,
        )
        return False
    print(f"  PASS: {' '.join(args[:2])} → {result.stdout.strip()[:80]}")
    return True


def main():
    failures = 0

    # --- Detector execution header needles ---
    header_needles = [
        "CameraDetectorRunStatus",
        "CameraDetectorExecutionState",
        "target_config_path",
        "output_dir",
        "command_line",
        "stdout_text",
        "stderr_text",
        "generated_observations_path",
        "auto_load_observations",
        "draw_camera_detector_section",
        "get_detector_execution_state",
    ]
    if not check_needles(DETECTOR_HEADER, header_needles, "detector header"):
        failures += 1

    # --- Detector execution source needles ---
    src_needles = [
        "CameraDetectorExecutionState",
        "CameraDetectorRunStatus",
        "Detect",
        "prepare_camera_workflow_configuration",
        "target_config_path",
        "output_dir",
        "command_line",
        "stdout_text",
        "auto_load_observations",
        "generated_observations_path",
        "detect-targets-debug",
        "target_observations.yaml",
        "trigger_load_camera_target_observations",
        "shell_quote",
        "find_mscal_cli_binary",
    ]
    if not check_needles(DETECTOR_SRC, src_needles, "detector source"):
        failures += 1

    # --- target_observation_panel.hpp exposes trigger function ---
    trigger_needles = [
        "trigger_load_camera_target_observations",
    ]
    if not check_needles(TARGET_OBS_HEADER, trigger_needles, "target obs header"):
        failures += 1

    # --- camera_data_source_panel.hpp exposes CameraDataSourceInfo ---
    datasource_needles = [
        "CameraDataSourceInfo",
        "get_camera_data_source_info",
        "image_format",
    ]
    if not check_needles(DATA_SOURCE_HEADER, datasource_needles, "data source header"):
        failures += 1

    # --- Wave doc ---
    doc_needles = [
        "M6h4a",
        "CameraDetectorExecutionState",
        "CameraDetectorRunStatus",
        "Run Target Detection",
        "detect-targets-debug",
        "target_observations.yaml",
        "auto_load_observations",
        "output_dir",
        "command_line",
        "generated_observations_path",
        "blocking",
    ]
    if not check_needles(WAVE_DOC, doc_needles, "wave doc"):
        failures += 1

    # --- Binary smokes (existing smokes must still pass) ---
    binary = find_binary()
    if binary is None:
        print(
            "NOTE: mscal-gui binary not found; skipping binary smoke tests.\n"
            "      Build with 'cmake --build build/desktop-dev' to enable."
        )
    else:
        print(f"Binary: {binary}")

        if not run_smoke(binary, ["--smoke-exit"], "smoke-exit: ok"):
            failures += 1

        if not run_smoke(
            binary,
            ["--open-artifacts", ARTIFACTS_FIXTURE, "--smoke-exit-after-load"],
            "smoke-exit-after-load: ok",
        ):
            failures += 1

        if not run_smoke(
            binary,
            [
                "--camera-data-source",
                IMAGE_FOLDER_FIXTURE,
                "--camera-data-source-format",
                "image_folder",
                "--smoke-exit-after-camera-load",
            ],
            "smoke-exit-after-camera-load: ok",
        ):
            failures += 1

        if not run_smoke(
            binary,
            [
                "--target-observations",
                CHECKERBOARD_OBS,
                "--smoke-exit-after-target-load",
            ],
            "smoke-exit-after-target-load: ok",
        ):
            failures += 1

        # Coverage smokes must still pass.
        if not run_smoke(
            binary,
            [
                "--target-observations",
                CHECKERBOARD_OBS,
                "--smoke-exit-after-coverage",
            ],
            "smoke-exit-after-coverage: ok",
        ):
            failures += 1

        if not run_smoke(
            binary,
            [
                "--target-observations",
                CHECKERBOARD_OBS,
                "--smoke-image-width",
                "640",
                "--smoke-image-height",
                "480",
                "--smoke-exit-after-coverage",
            ],
            "smoke-exit-after-coverage: ok",
        ):
            failures += 1

        if not run_smoke(
            binary,
            [
                "--target-observations",
                APRILGRID_OBS,
                "--smoke-image-width",
                "640",
                "--smoke-image-height",
                "480",
                "--smoke-exit-after-coverage",
            ],
            "smoke-exit-after-coverage: ok",
        ):
            failures += 1

    if failures:
        print(f"\nFAIL: {failures} check(s) failed.", file=sys.stderr)
        sys.exit(1)

    print("\nPASS: all M6h4a checks passed.")
    sys.exit(0)


if __name__ == "__main__":
    main()
