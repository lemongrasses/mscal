#!/usr/bin/env python3
"""M6h3: Native GUI camera target observation preview presence check.

Validates that:
- camera_target_observation_panel.hpp defines CameraTargetObservationPreviewState
  with all required fields.
- camera_target_observation_panel.cpp contains the expected UI strings.
- The wave doc exists with the expected content.
- Headless binary smokes pass: --smoke-exit, artifact review, camera load,
  and target_observations.yaml load (checkerboard + aprilgrid fixtures).
"""

import os
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

PANEL_HEADER = os.path.join(
    REPO, "gui", "workbench", "camera_target_observation_panel.hpp"
)
PANEL_SRC = os.path.join(
    REPO, "gui", "workbench", "camera_target_observation_panel.cpp"
)
WAVE_DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "m6h3_camera_target_observation_preview.md",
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

    # --- Header needles ---
    header_needles = [
        "CameraTargetObservationPreviewState",
        "observations_path",
        "view_count",
        "observation_count",
        "frames_with_observations",
        "selected_frame_observation_count",
        "show_points",
        "show_labels",
        "draw_camera_target_observation_section",
        "draw_target_obs_frame_overlay",
        "smoke_scan_target_observations",
        "TargetObsScanResult",
    ]
    if not check_needles(PANEL_HEADER, header_needles, "panel header"):
        failures += 1

    # --- Source needles ---
    src_needles = [
        "CameraTargetObservationPreviewState",
        "5. Dataset Quality",
        "Advanced / Load existing observations",
        "Load Observations",
        "show_points",
        "show_labels",
        "frames_with_observations",
        "selected_frame_observation_count",
        "checkerboard",
        "AprilGrid",
        "target_observations.yaml",
        "draw_camera_corner_overlay",
        "draw_target_obs_frame_overlay",
        "smoke_scan_target_observations",
        "basename_to_obs_idx",
    ]
    if not check_needles(PANEL_SRC, src_needles, "panel source"):
        failures += 1

    # --- Wave doc ---
    doc_needles = [
        "M6h3",
        "target_observations.yaml",
        "checkerboard",
        "AprilGrid",
        "draw_target_obs_frame_overlay",
        "smoke-exit-after-target-load",
        "frames_with_observations",
        "show_points",
        "show_labels",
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

        if not run_smoke(binary, ["--smoke-exit"], "smoke-exit: ok"):
            failures += 1

        if not run_smoke(
            binary,
            [
                "--open-artifacts",
                ARTIFACTS_FIXTURE,
                "--smoke-exit-after-load",
            ],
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
                "--camera-data-source",
                EUROC_FIXTURE,
                "--camera-data-source-format",
                "euroc_camera",
                "--smoke-exit-after-camera-load",
            ],
            "smoke-exit-after-camera-load: ok",
        ):
            failures += 1

        # Target observations smoke — checkerboard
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

        # Target observations smoke — aprilgrid
        if not run_smoke(
            binary,
            [
                "--target-observations",
                APRILGRID_OBS,
                "--smoke-exit-after-target-load",
            ],
            "smoke-exit-after-target-load: ok",
        ):
            failures += 1

    if failures:
        print(f"\nFAIL: {failures} check(s) failed.", file=sys.stderr)
        sys.exit(1)

    print("\nPASS: all M6h3 checks passed.")
    sys.exit(0)


if __name__ == "__main__":
    main()
