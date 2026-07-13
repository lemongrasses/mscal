#!/usr/bin/env python3
"""M6h2: Native GUI camera data source selector and image preview presence check.

Validates that:
- camera_data_source_panel.hpp defines the expected GUI types.
- camera_data_source_panel.cpp contains the expected UI strings.
- The wave doc exists with the expected content.
- Headless binary smoke passes (--smoke-exit, --open-artifacts --smoke-exit-after-load).
- Camera dataset scan smoke passes for image_folder and euroc_camera fixtures.
"""

import os
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

PANEL_HEADER = os.path.join(
    REPO, "gui", "workbench", "camera_data_source_panel.hpp"
)
PANEL_SRC = os.path.join(
    REPO, "gui", "workbench", "camera_data_source_panel.cpp"
)
WAVE_DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "m6h2_camera_data_source_image_preview.md",
)
GUI_BINARY = os.path.join(
    REPO, "build", "desktop-dev", "apps", "mscal_gui", "mscal-gui"
)
CHECKERBOARD_ARTIFACTS = os.path.join(
    REPO, "examples", "artifacts", "camera_checkerboard_synthetic", "artifacts.yaml"
)
IMAGE_FOLDER_FIXTURE = os.path.join(
    REPO, "tests", "fixtures", "images", "aprilgrid_synthetic"
)
EUROC_FIXTURE = os.path.join(
    REPO,
    "tests",
    "fixtures",
    "euroc",
    "euroc_camera_minimal",
    "mav0",
    "cam0",
)

HEADER_NEEDLES = [
    "CameraDataSourceType",
    "CameraDataSourceConfig",
    "CameraFramePreview",
    "CameraDatasetPreviewState",
    "ImageFolder",
    "EurocCamera",
    "CameraDatasetScanResult",
    "smoke_scan_camera_dataset",
]

SHELL_NEEDLES = [
    "1. Source",
    "Session name",
    "Raw dataset path",
    "Dataset Summary",
    "Image Preview",
    "Scan / Load Dataset",
    "Image Folder",
    "EuRoC Camera",
    "Camera Calibration Workflow",
    "M6h3",
    "M6h4",
    "M6h5",
]

WAVE_DOC_NEEDLES = [
    "M6h2",
    "data source",
    "image_folder",
    "euroc_camera",
    "Image Preview",
    "Dataset Summary",
    "Scan / Load Dataset",
    "CameraDataSourceConfig",
    "CameraDatasetPreviewState",
]


def check_needles(path: str, needles: list[str], label: str) -> list[str]:
    if not os.path.isfile(path):
        return [f"file not found: {os.path.relpath(path, REPO)}"]
    text = open(path, encoding="utf-8").read()
    return [
        f"  [{label}] missing: {needle!r}"
        for needle in needles
        if needle not in text
    ]


def run_binary(args: list[str], label: str) -> list[str]:
    if not os.path.isfile(GUI_BINARY):
        print(f"  SKIP {label}: binary not found (not a desktop-dev build)")
        return []
    try:
        result = subprocess.run(
            [GUI_BINARY] + args,
            capture_output=True,
            text=True,
            timeout=15,
        )
        if result.returncode != 0:
            return [
                f"  [{label}] exited {result.returncode}",
                f"    stdout: {result.stdout.strip()}",
                f"    stderr: {result.stderr.strip()}",
            ]
        return []
    except subprocess.TimeoutExpired:
        return [f"  [{label}] timed out"]
    except Exception as exc:
        return [f"  [{label}] error: {exc}"]


def main() -> int:
    errors: list[str] = []

    errors += check_needles(PANEL_HEADER, HEADER_NEEDLES, "camera_data_source_panel.hpp")
    errors += check_needles(PANEL_SRC, SHELL_NEEDLES, "camera_data_source_panel.cpp")
    errors += check_needles(WAVE_DOC, WAVE_DOC_NEEDLES, "wave doc")

    # Existing artifact smoke
    errors += run_binary(["--smoke-exit"], "--smoke-exit")
    errors += run_binary(
        ["--open-artifacts", CHECKERBOARD_ARTIFACTS, "--smoke-exit-after-load"],
        "--open-artifacts --smoke-exit-after-load",
    )

    # Camera dataset scan smoke — image_folder
    if os.path.isdir(IMAGE_FOLDER_FIXTURE):
        errors += run_binary(
            [
                "--camera-data-source", IMAGE_FOLDER_FIXTURE,
                "--camera-data-source-format", "image_folder",
                "--smoke-exit-after-camera-load",
            ],
            "--camera-data-source image_folder smoke",
        )
    else:
        print(f"  SKIP image_folder smoke: fixture not found")

    # Camera dataset scan smoke — euroc_camera
    if os.path.isdir(EUROC_FIXTURE):
        errors += run_binary(
            [
                "--camera-data-source", EUROC_FIXTURE,
                "--camera-data-source-format", "euroc_camera",
                "--smoke-exit-after-camera-load",
            ],
            "--camera-data-source euroc_camera smoke",
        )
    else:
        print(f"  SKIP euroc_camera smoke: fixture not found")

    if errors:
        print("FAIL: e2e_native_gui_camera_data_source_preview", file=sys.stderr)
        for e in errors:
            print(e, file=sys.stderr)
        return 1

    needle_count = len(HEADER_NEEDLES) + len(SHELL_NEEDLES) + len(WAVE_DOC_NEEDLES)
    print(
        f"OK: camera data source preview checks passed "
        f"({needle_count} needles, binary smokes skipped if no build)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
