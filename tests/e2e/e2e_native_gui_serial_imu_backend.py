#!/usr/bin/env python3
"""M8g: Serial (UART) live IMU backend, GUI integration.

Tests:
  1. Headless serial IMU recording smoke (--smoke-exit-after-serial-imu-
     record --live-capture-output-dir <dir> --serial-imu-device <path>):
     runs a full configure/open/start/wait/stop cycle in-process against a
     deterministic newline-delimited CSV fixture file (the same wire
     grammar a real serial device would send) -- no real serial hardware,
     no display required.
  2. Headless smoke with an invalid device (path does not exist): must fail
     with a structured, non-crashing error (non-zero exit), never a crash.
  3. Xvfb render-frame passes exercising --guided-imu-source-type
     serial_imu with --live-capture-autorun (1280x800 and a 640px narrow
     layout), so the panel reaches a Finalized state and hands off into the
     existing CSV guided workflow before the first frame renders. Requires
     Xvfb; skipped when xvfb-run is not installed.

The "Serial Live IMU option disabled when the capability is absent" state
was verified manually (not automated here) by configuring a second,
throwaway build with -DMSCAL_WITH_SERIAL_IMU_BACKEND=OFF, since building a
second GUI binary variant just for one assertion is disproportionate for an
automated gate; see docs/manual_validation/runs/
m8g_first_real_imu_backend.md for the command and observed output. This
mirrors how M8f handled the same check for MSCAL_WITH_OPENCV_CAMERA_BACKEND.

Skips gracefully when the GUI binary is not built (system-deps preset,
where MSCAL_WITH_GUI=OFF) or xvfb-run is not installed. All runtime
recordings/screenshots are written under a session-scoped tempdir and
removed at the end; nothing is written into the repository.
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
    recording is never overwritten (M8d), so back-to-back autoruns in this
    script must clear it first or the second would see a directory-
    collision failure instead of the state under test."""
    shutil.rmtree(os.path.join("/tmp/mscal", session_name), ignore_errors=True)


def make_fixture(tmp: str) -> str:
    """Writes a deterministic newline-delimited CSV fixture -- the same
    wire grammar a real serial device would stream -- and returns its
    path."""
    path = os.path.join(tmp, "imu_fixture.csv")
    with open(path, "w") as f:
        f.write("timestamp_ns,wx,wy,wz,ax,ay,az\n")
        for i in range(5):
            t = 1_000_000_000 + i * 5_000_000
            f.write(f"{t},0.0{i},-0.02,0.03,0.1,-0.1,9.81\n")
    return path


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

    with tempfile.TemporaryDirectory(prefix="mscal_m8g_e2e_") as tmp:
        device = make_fixture(tmp)

        # ------------------------------------------------------------------ #
        # Headless serial IMU recording smoke (no display).
        # ------------------------------------------------------------------ #
        out_dir = os.path.join(tmp, "recording")
        r = run(
            [
                GUI_BINARY,
                "--smoke-exit-after-serial-imu-record",
                "--live-capture-output-dir", out_dir,
                "--serial-imu-device", device,
            ]
        )
        if r.returncode == 0 and "smoke-exit-after-serial-imu-record: ok" in r.stdout:
            passes.append("--smoke-exit-after-serial-imu-record: exit 0")
        else:
            errors.append(
                f"serial-imu-record failed (exit={r.returncode})\n"
                f"  stdout: {r.stdout.strip()}\n"
                f"  stderr: {r.stderr.strip()}"
            )

        # Invalid device: no such path at all -- must fail cleanly.
        bogus_device = os.path.join(tmp, "does_not_exist.csv")
        r = run(
            [
                GUI_BINARY,
                "--smoke-exit-after-serial-imu-record",
                "--live-capture-output-dir", os.path.join(tmp, "recording_invalid"),
                "--serial-imu-device", bogus_device,
            ]
        )
        crash = check_no_imgui_crash(r, "serial-imu-record invalid device")
        if r.returncode != 0 and crash is None:
            passes.append("--serial-imu-device invalid source: fails cleanly")
        elif crash:
            errors.append(crash)
        else:
            errors.append(
                "serial-imu-record with an invalid device unexpectedly "
                f"succeeded (exit={r.returncode})"
            )

        # ------------------------------------------------------------------ #
        # Xvfb: guided Serial Live IMU autorun to a Finalized handoff.
        # ------------------------------------------------------------------ #
        xvfb_run = shutil.which("xvfb-run")
        if xvfb_run is None:
            skips.append(
                "xvfb-run not found - serial IMU render-frame checks skipped\n"
                "       install with: sudo apt-get install xvfb"
            )
        else:
            clean_default_managed_session("imu-calibration")
            r = run(
                [
                    xvfb_run, "-a", GUI_BINARY,
                    "--window-size", "1280x800",
                    "--start-page", "imu",
                    "--guided-imu-source-type", "serial_imu",
                    "--serial-imu-device", device,
                    "--live-capture-autorun",
                    "--smoke-render-frames", "3",
                ],
                timeout=60,
            )
            crash = check_no_imgui_crash(r, "serial IMU autorun render-frame")
            if r.returncode == 0 and crash is None:
                passes.append("xvfb serial IMU autorun (3 frames): exit 0")
            elif crash:
                errors.append(crash)
            else:
                errors.append(
                    f"xvfb serial IMU autorun failed (exit={r.returncode})\n"
                    f"  stdout: {r.stdout.strip()}\n"
                    f"  stderr: {r.stderr.strip()}"
                )

            # Narrow (640px) layout with a serial-imu-source autorun handoff.
            clean_default_managed_session("imu-calibration")
            r = run(
                [
                    xvfb_run, "-a", GUI_BINARY,
                    "--window-size", "640x800",
                    "--start-page", "imu",
                    "--guided-imu-source-type", "serial_imu",
                    "--serial-imu-device", device,
                    "--live-capture-autorun",
                    "--smoke-render-frames", "3",
                ],
                timeout=60,
            )
            crash = check_no_imgui_crash(r, "serial IMU autorun narrow-layout")
            if r.returncode == 0 and crash is None:
                passes.append("xvfb serial IMU autorun narrow 640px (3 frames): exit 0")
            elif crash:
                errors.append(crash)
            else:
                errors.append(
                    f"xvfb serial IMU autorun narrow-layout failed (exit={r.returncode})\n"
                    f"  stdout: {r.stdout.strip()}\n"
                    f"  stderr: {r.stderr.strip()}"
                )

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
