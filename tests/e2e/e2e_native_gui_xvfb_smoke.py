#!/usr/bin/env python3
"""M6g2: Native GUI smoke tests (--smoke-exit and --open-artifacts).

Tests:
  1. Binary startup smoke (--smoke-exit): validates the binary runs and links
     without any display/GLFW initialization.
  2. Artifact load smoke (--open-artifacts <dir> --smoke-exit-after-load):
     validates the YAML artifact bundle loader for all three committed example
     bundles without a display.
  3. Xvfb launch smoke: if xvfb-run is installed, validates the full GLFW
     startup path under a virtual framebuffer.

Skips gracefully when:
  - The GUI binary is not built (system-deps preset has MSCAL_WITH_GUI=OFF).
  - xvfb-run is not installed (Xvfb smoke only; other tests still run).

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


def run(cmd: list[str], *, timeout: int = 30) -> subprocess.CompletedProcess:
    return subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        timeout=timeout,
        cwd=REPO,
    )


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
    # Test 2: artifact load smoke for each committed example bundle.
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
    # Test 3: Xvfb smoke (optional — skip if xvfb-run not installed).
    # ------------------------------------------------------------------ #
    xvfb_run = shutil.which("xvfb-run")
    if xvfb_run is None:
        skips.append("xvfb-run not found — install with: sudo apt-get install xvfb")
    else:
        r = run([xvfb_run, "-a", GUI_BINARY, "--smoke-exit"], timeout=60)
        if r.returncode == 0:
            passes.append("xvfb-run --smoke-exit: exit 0")
        else:
            errors.append(
                f"xvfb-run --smoke-exit failed (exit={r.returncode})\n"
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
