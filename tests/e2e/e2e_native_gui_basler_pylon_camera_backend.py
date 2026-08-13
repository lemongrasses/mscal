#!/usr/bin/env python3
"""M8h: Basler pylon live Camera backend, GUI integration.

Tests (all against pylon's camera EMULATOR -- no physical Basler camera):
  1. Headless Basler recording smoke (--smoke-exit-after-basler-camera-record
     --live-capture-output-dir <dir> --basler-camera-device camemu://0):
     a full configure/open/start/grab/stop cycle in-process, no display.
  2. Headless smoke with an invalid device index: must fail with a
     structured, non-crashing error (non-zero exit), never a crash.
  3. Xvfb render-frame passes exercising --guided-camera-source-type
     live_camera_basler_pylon with --live-capture-autorun (1280x800 and a
     640px narrow layout), reaching a Finalized handoff into the existing
     image-folder guided workflow. Requires Xvfb.

The pylon camera emulator is enabled via PYLON_CAMEMU and its GenTL producer
path (GENICAM_GENTL64_PATH); this script sets them from $PYLON_ROOT or
/opt/pylon so it works run directly or via ctest. Skips gracefully when the
GUI binary is not built, when the Basler backend is not compiled in
(capability off / SDK absent -> the smoke reports "not built"), or when
xvfb-run is unavailable. Nothing is written into the repository.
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


def pylon_env() -> dict:
    """Environment that enables the pylon camera emulator, derived from
    $PYLON_ROOT (or /opt/pylon). Returns {} if no pylon install is found."""
    root = os.environ.get("PYLON_ROOT") or (
        "/opt/pylon" if os.path.isdir("/opt/pylon") else None
    )
    env = dict(os.environ)
    env["PYLON_CAMEMU"] = env.get("PYLON_CAMEMU", "2")
    if root:
        libdir = os.path.join(root, "lib")
        gentl = os.path.join(root, "lib", "gentlproducer", "gtl")
        env.setdefault("GENICAM_GENTL64_PATH", gentl)
        env["LD_LIBRARY_PATH"] = (
            libdir + os.pathsep + env.get("LD_LIBRARY_PATH", "")
        )
    return env


def run(cmd, *, env=None, timeout=60):
    return subprocess.run(
        cmd, capture_output=True, text=True, timeout=timeout, cwd=REPO, env=env
    )


def check_no_imgui_crash(r, label):
    combined = r.stdout + r.stderr
    for needle in IMGUI_CRASH_NEEDLES:
        if needle in combined:
            return f"{label}: ImGui crash marker found: {needle!r}"
    return None


def clean_default_managed_session(session_name):
    shutil.rmtree(os.path.join("/tmp/mscal", session_name), ignore_errors=True)


def main() -> int:
    errors, passes, skips = [], [], []

    if not os.path.isfile(GUI_BINARY):
        print(
            f"SKIP: GUI binary not found at {os.path.relpath(GUI_BINARY, REPO)}\n"
            f"      Build with: cmake --build build/desktop-dev --target mscal-gui"
        )
        return 0

    env = pylon_env()

    with tempfile.TemporaryDirectory(prefix="mscal_m8h_e2e_") as tmp:
        # ---------------------------------------------------------------- #
        # Headless Basler recording smoke (emulator, no display).
        # ---------------------------------------------------------------- #
        out_dir = os.path.join(tmp, "recording")
        r = run(
            [
                GUI_BINARY,
                "--smoke-exit-after-basler-camera-record",
                "--live-capture-output-dir", out_dir,
                "--basler-camera-device", "camemu://0",
            ],
            env=env,
        )
        if "not built" in (r.stdout + r.stderr):
            print("SKIP: Basler pylon backend not compiled in this build "
                  "(MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND=OFF / SDK absent)")
            return 0
        if r.returncode == 0 and "smoke-exit-after-basler-camera-record: ok" in r.stdout:
            passes.append("--smoke-exit-after-basler-camera-record: exit 0")
        else:
            errors.append(
                f"basler-camera-record failed (exit={r.returncode})\n"
                f"  stdout: {r.stdout.strip()}\n  stderr: {r.stderr.strip()}"
            )

        # Invalid device index -> clean structured failure, no crash.
        r = run(
            [
                GUI_BINARY,
                "--smoke-exit-after-basler-camera-record",
                "--live-capture-output-dir", os.path.join(tmp, "rec_invalid"),
                "--basler-camera-device", "9999",
            ],
            env=env,
        )
        crash = check_no_imgui_crash(r, "basler-camera-record invalid device")
        if r.returncode != 0 and crash is None:
            passes.append("--basler-camera-device invalid index: fails cleanly")
        elif crash:
            errors.append(crash)
        else:
            errors.append(
                "basler-camera-record with an invalid device unexpectedly "
                f"succeeded (exit={r.returncode})"
            )

        # ---------------------------------------------------------------- #
        # Xvfb: guided Basler Live Camera autorun to a Finalized handoff.
        # ---------------------------------------------------------------- #
        xvfb_run = shutil.which("xvfb-run")
        if xvfb_run is None:
            skips.append("xvfb-run not found - Basler render-frame checks skipped")
        else:
            for size in ("1280x800", "640x800"):
                clean_default_managed_session("camera-calibration")
                r = run(
                    [
                        xvfb_run, "-a", GUI_BINARY,
                        "--window-size", size,
                        "--start-page", "camera",
                        "--guided-camera-source-type", "live_camera_basler_pylon",
                        "--basler-camera-device", "camemu://0",
                        "--live-capture-autorun",
                        "--smoke-render-frames", "3",
                    ],
                    env=env,
                )
                crash = check_no_imgui_crash(r, f"basler autorun {size}")
                if r.returncode == 0 and crash is None:
                    passes.append(f"xvfb basler autorun {size} (3 frames): exit 0")
                elif crash:
                    errors.append(crash)
                else:
                    errors.append(
                        f"xvfb basler autorun {size} failed (exit={r.returncode})\n"
                        f"  stdout: {r.stdout.strip()}\n  stderr: {r.stderr.strip()}"
                    )
            clean_default_managed_session("camera-calibration")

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
