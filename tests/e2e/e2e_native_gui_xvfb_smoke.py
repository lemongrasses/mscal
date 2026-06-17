#!/usr/bin/env python3
"""M6g2/M6g4: Native GUI smoke tests (--smoke-exit, --open-artifacts, --smoke-render-frames).

Tests:
  1. Binary startup smoke (--smoke-exit): validates the binary runs and links
     without any display/GLFW initialization. No display required.
  2. Artifact load smoke (--open-artifacts <dir> --smoke-exit-after-load):
     validates the YAML artifact bundle loader for all three committed example
     bundles. Pure YAML parsing; no display required. Does NOT exercise the
     ImGui render path (cannot catch BeginChild/EndChild mismatches).
  3. Render-frame smoke (--open-artifacts <dir> --smoke-render-frames 3):
     loads an artifact bundle, runs 3 full ImGui render frames, and exits.
     Catches ImGui Begin/End and BeginChild/EndChild pairing bugs.
     Requires Xvfb (xvfb-run). Skipped when xvfb-run is not installed.

Skips gracefully when:
  - The GUI binary is not built (system-deps preset has MSCAL_WITH_GUI=OFF).
  - xvfb-run is not installed (render-frame and Xvfb smokes skip; other tests run).

No real EuRoC data is required; all artifact load tests use committed examples.
"""

import os
import shutil
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

GUI_BINARY = os.path.join(
    REPO, "build", "desktop-dev", "apps", "mscal_gui", "mscal-gui"
)

EXAMPLE_BUNDLES = [
    os.path.join(REPO, "examples", "artifacts", "camera_checkerboard_synthetic"),
    os.path.join(REPO, "examples", "artifacts", "camera_aprilgrid_synthetic"),
    os.path.join(REPO, "examples", "artifacts", "camera_calibrate_minimal"),
]

IMGUI_CRASH_NEEDLES = [
    "Must call EndChild()",
    "Assertion",
    "Aborted",
    "imgui-error",
]


def run(cmd: list[str], *, timeout: int = 30) -> subprocess.CompletedProcess:
    return subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        timeout=timeout,
        cwd=REPO,
    )


def check_no_imgui_crash(r: subprocess.CompletedProcess, label: str) -> str | None:
    combined = r.stdout + r.stderr
    for needle in IMGUI_CRASH_NEEDLES:
        if needle in combined:
            return f"{label}: ImGui crash marker found: {needle!r}"
    return None


def main() -> int:
    errors: list[str] = []
    passes: list[str] = []
    skips: list[str] = []

    # ------------------------------------------------------------------ #
    # Guard: GUI binary must exist (desktop-dev; not system-deps).
    # ------------------------------------------------------------------ #
    if not os.path.isfile(GUI_BINARY):
        print(
            f"SKIP: GUI binary not found at {os.path.relpath(GUI_BINARY, REPO)}\n"
            f"      Build with: cmake --build build/desktop-dev --target mscal-gui"
        )
        return 0  # skip, not fail

    # ------------------------------------------------------------------ #
    # Test 1: binary startup smoke (no display needed).
    # ------------------------------------------------------------------ #
    r = run([GUI_BINARY, "--smoke-exit"])
    if r.returncode == 0 and "smoke-exit: ok" in r.stdout:
        passes.append("--smoke-exit: exit 0")
    else:
        errors.append(
            f"--smoke-exit failed (exit={r.returncode})\n"
            f"  stdout: {r.stdout.strip()}\n"
            f"  stderr: {r.stderr.strip()}"
        )

    # ------------------------------------------------------------------ #
    # Test 2: YAML artifact load smoke (no display needed).
    # NOTE: this validates the bundle YAML loader only, not the ImGui render
    # path. Use --smoke-render-frames (Test 3) to catch rendering bugs.
    # ------------------------------------------------------------------ #
    for bundle_dir in EXAMPLE_BUNDLES:
        rel = os.path.relpath(bundle_dir, REPO)
        r = run([GUI_BINARY, "--open-artifacts", bundle_dir, "--smoke-exit-after-load"])
        if r.returncode == 0 and "smoke-exit-after-load: ok" in r.stdout:
            passes.append(f"--open-artifacts {rel}: exit 0")
        else:
            errors.append(
                f"--open-artifacts {rel} failed (exit={r.returncode})\n"
                f"  stdout: {r.stdout.strip()}\n"
                f"  stderr: {r.stderr.strip()}"
            )

    # Also test accepting the artifacts.yaml file path directly.
    artifacts_yaml = os.path.join(EXAMPLE_BUNDLES[0], "artifacts.yaml")
    r = run([GUI_BINARY, "--open-artifacts", artifacts_yaml, "--smoke-exit-after-load"])
    if r.returncode == 0:
        passes.append("--open-artifacts <dir>/artifacts.yaml: exit 0")
    else:
        errors.append(
            f"--open-artifacts (file path) failed (exit={r.returncode})\n"
            f"  stdout: {r.stdout.strip()}\n"
            f"  stderr: {r.stderr.strip()}"
        )

    # ------------------------------------------------------------------ #
    # Test 3: render-frame smoke (requires Xvfb; catches ImGui Begin/End bugs).
    # ------------------------------------------------------------------ #
    xvfb_run = shutil.which("xvfb-run")
    if xvfb_run is None:
        skips.append(
            "xvfb-run not found — render-frame smoke skipped\n"
            "       install with: sudo apt-get install xvfb"
        )
    else:
        # 3a: --smoke-exit under Xvfb (GLFW init smoke).
        r = run([xvfb_run, "-a", GUI_BINARY, "--smoke-exit"], timeout=60)
        if r.returncode == 0:
            passes.append("xvfb-run --smoke-exit: exit 0")
        else:
            errors.append(
                f"xvfb-run --smoke-exit failed (exit={r.returncode})\n"
                f"  stdout: {r.stdout.strip()}\n"
                f"  stderr: {r.stderr.strip()}"
            )

        # 3b: render-frame smoke with checkerboard synthetic bundle.
        checkerboard = EXAMPLE_BUNDLES[0]
        r = run(
            [
                xvfb_run, "-a", GUI_BINARY,
                "--open-artifacts", checkerboard,
                "--smoke-render-frames", "3",
            ],
            timeout=60,
        )
        crash = check_no_imgui_crash(r, "render-frame checkerboard")
        if r.returncode == 0 and crash is None:
            passes.append("xvfb render-frame (checkerboard, 3 frames): exit 0")
        elif crash:
            errors.append(crash)
        else:
            errors.append(
                f"xvfb render-frame (checkerboard) failed (exit={r.returncode})\n"
                f"  stdout: {r.stdout.strip()}\n"
                f"  stderr: {r.stderr.strip()}"
            )

        # 3c: render-frame smoke with AprilGrid synthetic bundle.
        aprilgrid = EXAMPLE_BUNDLES[1]
        r = run(
            [
                xvfb_run, "-a", GUI_BINARY,
                "--open-artifacts", aprilgrid,
                "--smoke-render-frames", "3",
            ],
            timeout=60,
        )
        crash = check_no_imgui_crash(r, "render-frame aprilgrid")
        if r.returncode == 0 and crash is None:
            passes.append("xvfb render-frame (aprilgrid, 3 frames): exit 0")
        elif crash:
            errors.append(crash)
        else:
            errors.append(
                f"xvfb render-frame (aprilgrid) failed (exit={r.returncode})\n"
                f"  stdout: {r.stdout.strip()}\n"
                f"  stderr: {r.stderr.strip()}"
            )

    # ------------------------------------------------------------------ #
    # Report.
    # ------------------------------------------------------------------ #
    for p in passes:
        print(f"  OK: {p}")
    for s in skips:
        print(f"SKIP: {s}")
    if errors:
        print(f"\nFAIL: {len(errors)} error(s):", file=sys.stderr)
        for e in errors:
            print(f"  {e}", file=sys.stderr)
        return 1

    print(f"\nOK: {len(passes)} check(s) passed, {len(skips)} skipped")
    return 0


if __name__ == "__main__":
    sys.exit(main())
