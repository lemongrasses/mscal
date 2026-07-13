#!/usr/bin/env python3
"""M6h4b: Native GUI camera config picker polish presence check.

Validates that:
- camera_workflow_config.hpp defines CameraWorkflowConfigState with all fields.
- camera_workflow_config.cpp implements candidate inference and the UI section.
- camera_detector_execution.cpp reads target-config from the shared state.
- The wave doc exists with expected content.
- Headless binary smokes pass: existing smokes + config-load smoke.
"""

import os
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

CONFIG_HEADER = os.path.join(
    REPO, "gui", "workbench", "camera_workflow_config.hpp"
)
CONFIG_SRC = os.path.join(
    REPO, "gui", "workbench", "camera_workflow_config.cpp"
)
DETECTOR_SRC = os.path.join(
    REPO, "gui", "workbench", "camera_detector_execution.cpp"
)
WAVE_DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "m6h4b_gui_camera_config_picker.md",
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
EUROC_FIXTURE = os.path.join(
    REPO, "tests", "fixtures", "euroc", "euroc_camera_minimal", "mav0", "cam0"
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

    # --- Config picker header needles ---
    header_needles = [
        "CameraWorkflowConfigState",
        "target_config_path",
        "camera_config_path",
        "candidate_target_configs",
        "candidate_camera_configs",
        "target_config_exists",
        "camera_config_exists",
        "draw_camera_workflow_config_section",
        "refresh_config_candidates",
        "get_camera_workflow_config",
        "ConfigCandidateSmokeResult",
        "sensor_yaml_found",
    ]
    if not check_needles(CONFIG_HEADER, header_needles, "config header"):
        failures += 1

    # --- Config picker source needles ---
    src_needles = [
        "CameraWorkflowConfigState",
        "Advanced / Import Existing",
        "draw_guided_camera_config_section",
        "target_config_path",
        "camera_config_path",
        "candidate_target_configs",
        "candidate_camera_configs",
        "Refresh candidates",
        "Use inferred sensor.yaml",
        "sensor.yaml",
        "target-config",
        "camera-config",
        "has_target_keyword",
        "smoke_refresh_config_candidates",
        "refresh_config_candidates",
    ]
    if not check_needles(CONFIG_SRC, src_needles, "config source"):
        failures += 1

    # --- Detector source integration: reads target config from shared state ---
    detector_needles = [
        "get_camera_workflow_config",
        "prepare_camera_workflow_configuration",
        "complete imported YAML pair",
    ]
    if not check_needles(DETECTOR_SRC, detector_needles, "detector source"):
        failures += 1

    # --- Wave doc ---
    doc_needles = [
        "M6h4b",
        "CameraWorkflowConfigState",
        "Sensor / Target Config",
        "target_config_path",
        "camera_config_path",
        "candidate_target_configs",
        "sensor.yaml",
        "target-config",
        "camera-config",
        "Refresh candidates",
        "blocking",
    ]
    if not check_needles(WAVE_DOC, doc_needles, "wave doc"):
        failures += 1

    # --- Binary smokes ---
    binary = find_binary()
    if binary is None:
        print(
            "NOTE: mscal-gui binary not found; skipping binary smoke tests.\n"
            "      Build with 'cmake --build build/desktop-dev' to enable."
        )
    else:
        print(f"Binary: {binary}")

        # Existing smokes must still pass.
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

        # Config candidate smoke — EuRoC fixture has sensor.yaml.
        if os.path.isdir(EUROC_FIXTURE):
            if not run_smoke(
                binary,
                [
                    "--camera-data-source",
                    EUROC_FIXTURE,
                    "--camera-data-source-format",
                    "euroc_camera",
                    "--smoke-exit-after-config-load",
                ],
                "sensor_yaml=found",
            ):
                failures += 1
        else:
            print(f"NOTE: EuRoC fixture not found at {EUROC_FIXTURE}; "
                  "skipping config-load smoke.")

    if failures:
        print(f"\nFAIL: {failures} check(s) failed.", file=sys.stderr)
        sys.exit(1)

    print("\nPASS: all M6h4b checks passed.")
    sys.exit(0)


if __name__ == "__main__":
    main()
