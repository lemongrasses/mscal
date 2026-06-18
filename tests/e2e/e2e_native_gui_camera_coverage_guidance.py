#!/usr/bin/env python3
"""M6h4: Native GUI camera coverage guidance prototype presence check.

Validates that:
- camera_coverage_guidance.hpp defines CameraCoverageSummary with all required fields.
- camera_coverage_guidance.cpp contains Coverage Guidance UI strings and logic.
- The wave doc exists with the expected content.
- Headless binary smokes pass: existing smokes + coverage smoke with/without image dims.
"""

import os
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

COVERAGE_HEADER = os.path.join(
    REPO, "gui", "workbench", "camera_coverage_guidance.hpp"
)
COVERAGE_SRC = os.path.join(
    REPO, "gui", "workbench", "camera_coverage_guidance.cpp"
)
WAVE_DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "m6h4_camera_coverage_guidance.md",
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

    # --- Coverage guidance header needles ---
    header_needles = [
        "CameraCoverageCell",
        "CameraCoverageSummary",
        "image_area_coverage_ratio",
        "detected_frame_ratio",
        "grid_3x3",
        "guidance_messages",
        "top_left_covered",
        "top_right_covered",
        "bottom_left_covered",
        "bottom_right_covered",
        "compute_camera_coverage",
        "draw_camera_coverage_section",
        "draw_coverage_grid_overlay",
        "CoverageSmokeScanResult",
        "smoke_compute_coverage",
    ]
    if not check_needles(COVERAGE_HEADER, header_needles, "coverage header"):
        failures += 1

    # --- Coverage guidance source needles ---
    src_needles = [
        "CameraCoverageSummary",
        "Coverage Guidance",
        "image_area_coverage_ratio",
        "detected_frame_ratio",
        "grid_3x3",
        "guidance_messages",
        "top-left",
        "top-right",
        "bottom-left",
        "bottom-right",
        "covered cells",
        "kGoodCellsThreshold",
        "kGoodFramesThreshold",
        "coverage_ratio",
        "smoke_compute_coverage",
    ]
    if not check_needles(COVERAGE_SRC, src_needles, "coverage source"):
        failures += 1

    # --- Wave doc ---
    doc_needles = [
        "M6h4",
        "CameraCoverageSummary",
        "Coverage Guidance",
        "image_area_coverage_ratio",
        "detected_frame_ratio",
        "grid_3x3",
        "guidance_messages",
        "top-left",
        "bottom-right",
        "smoke-exit-after-coverage",
        "covered cells",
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

        # Coverage smoke — no image dims (image_size_unavailable path).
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

        # Coverage smoke — with image dims (real computation path).
        # checkerboard fixture: 8 frames, synthetic corners spread across image.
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

        # Coverage smoke — aprilgrid fixture with image dims.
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

    print("\nPASS: all M6h4 checks passed.")
    sys.exit(0)


if __name__ == "__main__":
    main()
