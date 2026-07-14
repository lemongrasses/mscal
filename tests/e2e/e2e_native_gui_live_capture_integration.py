#!/usr/bin/env python3
"""M8e: guided Live Camera/IMU capture integration.

Tests:
  1. Headless live-Camera recording smoke
     (--smoke-exit-after-live-camera-record --live-capture-output-dir <dir>
     [--live-capture-fake-profile <p>]): runs a full deterministic fake
     configure/open/start/allow/wait/stop cycle in-process and checks the
     finalized manifest status. No display required. Exercised for all
     three fake profiles (normal/disconnect/overflow).
  2. Headless live-IMU recording smoke (same shape, --smoke-exit-after-
     live-imu-record). No display required.
  3. Xvfb render-frame passes exercising --guided-camera-source-type
     live_camera / --guided-imu-source-type live_imu with
     --live-capture-autorun, so the panel reaches a Finalized state and
     hands off into the existing image-folder / CSV guided workflow before
     the first frame renders. Requires Xvfb; skipped when xvfb-run is not
     installed. Catches ImGui Begin/End pairing bugs the same way
     e2e_native_gui_xvfb_smoke.py does; does not decode the screenshot.

Skips gracefully when the GUI binary is not built (system-deps preset) or
xvfb-run is not installed. All runtime recordings/screenshots are written
under a session-scoped tempdir and removed at the end; nothing is written
into the repository.
"""

import os
import shutil
import subprocess
import sys
import tempfile

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

GUI_BINARY = os.path.join(
    REPO, "build", "desktop-dev", "apps", "mscal_gui", "mscal-gui"
)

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


def clean_default_managed_session(session_name: str) -> None:
    """Autorun has no --session-name flag, so every invocation writes to the
    same default managed workspace (/tmp/mscal/<session_name>/...); a
    recording is never overwritten (M8c/M8d), so back-to-back autoruns in
    this script must clear it first or the second one would see a
    directory-collision failure instead of the state under test."""
    shutil.rmtree(os.path.join("/tmp/mscal", session_name), ignore_errors=True)


def main() -> int:
    errors: list[str] = []
    passes: list[str] = []
    skips: list[str] = []

    if not os.path.isfile(GUI_BINARY):
        print(
            f"SKIP: GUI binary not found at {os.path.relpath(GUI_BINARY, REPO)}\n"
            f"      Build with: cmake --build build/desktop-dev --target mscal-gui"
        )
        return 0

    with tempfile.TemporaryDirectory(prefix="mscal_m8e_e2e_") as tmp:
        # ------------------------------------------------------------------ #
        # Headless live-Camera / live-IMU recording smoke (no display).
        # ------------------------------------------------------------------ #
        for profile in ("normal", "disconnect", "overflow"):
            out_dir = os.path.join(tmp, f"cam_{profile}")
            r = run(
                [
                    GUI_BINARY,
                    "--smoke-exit-after-live-camera-record",
                    "--live-capture-output-dir", out_dir,
                    "--live-capture-fake-profile", profile,
                ]
            )
            if r.returncode == 0 and "smoke-exit-after-live-camera-record: ok" in r.stdout:
                passes.append(f"--smoke-exit-after-live-camera-record ({profile}): exit 0")
            else:
                errors.append(
                    f"live-camera-record ({profile}) failed (exit={r.returncode})\n"
                    f"  stdout: {r.stdout.strip()}\n"
                    f"  stderr: {r.stderr.strip()}"
                )

            out_dir = os.path.join(tmp, f"imu_{profile}")
            r = run(
                [
                    GUI_BINARY,
                    "--smoke-exit-after-live-imu-record",
                    "--live-capture-output-dir", out_dir,
                    "--live-capture-fake-profile", profile,
                ]
            )
            if r.returncode == 0 and "smoke-exit-after-live-imu-record: ok" in r.stdout:
                passes.append(f"--smoke-exit-after-live-imu-record ({profile}): exit 0")
            else:
                errors.append(
                    f"live-imu-record ({profile}) failed (exit={r.returncode})\n"
                    f"  stdout: {r.stdout.strip()}\n"
                    f"  stderr: {r.stderr.strip()}"
                )

        # ------------------------------------------------------------------ #
        # Xvfb: guided Live source autorun to a Finalized handoff state.
        # ------------------------------------------------------------------ #
        xvfb_run = shutil.which("xvfb-run")
        if xvfb_run is None:
            skips.append(
                "xvfb-run not found - live-capture render-frame checks skipped\n"
                "       install with: sudo apt-get install xvfb"
            )
        else:
            clean_default_managed_session("camera-calibration")
            r = run(
                [
                    xvfb_run, "-a", GUI_BINARY,
                    "--window-size", "1280x800",
                    "--start-page", "camera",
                    "--guided-camera-source-type", "live_camera",
                    "--live-capture-autorun",
                    "--smoke-render-frames", "3",
                ],
                timeout=60,
            )
            crash = check_no_imgui_crash(r, "live Camera autorun render-frame")
            if r.returncode == 0 and crash is None:
                passes.append("xvfb live Camera autorun (3 frames): exit 0")
            elif crash:
                errors.append(crash)
            else:
                errors.append(
                    f"xvfb live Camera autorun failed (exit={r.returncode})\n"
                    f"  stdout: {r.stdout.strip()}\n"
                    f"  stderr: {r.stderr.strip()}"
                )

            clean_default_managed_session("imu-calibration")
            r = run(
                [
                    xvfb_run, "-a", GUI_BINARY,
                    "--window-size", "1280x800",
                    "--start-page", "imu",
                    "--guided-imu-source-type", "live_imu",
                    "--live-capture-autorun",
                    "--smoke-render-frames", "3",
                ],
                timeout=60,
            )
            crash = check_no_imgui_crash(r, "live IMU autorun render-frame")
            if r.returncode == 0 and crash is None:
                passes.append("xvfb live IMU autorun (3 frames): exit 0")
            elif crash:
                errors.append(crash)
            else:
                errors.append(
                    f"xvfb live IMU autorun failed (exit={r.returncode})\n"
                    f"  stdout: {r.stdout.strip()}\n"
                    f"  stderr: {r.stderr.strip()}"
                )

            # Narrow (640px) layout with a live-source autorun handoff.
            clean_default_managed_session("imu-calibration")
            r = run(
                [
                    xvfb_run, "-a", GUI_BINARY,
                    "--window-size", "640x800",
                    "--start-page", "imu",
                    "--guided-imu-source-type", "live_imu",
                    "--live-capture-autorun",
                    "--smoke-render-frames", "3",
                ],
                timeout=60,
            )
            crash = check_no_imgui_crash(r, "live IMU autorun narrow-layout")
            if r.returncode == 0 and crash is None:
                passes.append("xvfb live IMU autorun narrow 640px (3 frames): exit 0")
            elif crash:
                errors.append(crash)
            else:
                errors.append(
                    f"xvfb live IMU autorun narrow-layout failed (exit={r.returncode})\n"
                    f"  stdout: {r.stdout.strip()}\n"
                    f"  stderr: {r.stderr.strip()}"
                )

            clean_default_managed_session("camera-calibration")
            clean_default_managed_session("imu-calibration")

    # ---------------------------------------------------------------------- #
    # Report.
    # ---------------------------------------------------------------------- #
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
