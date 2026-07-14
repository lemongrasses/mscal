#!/usr/bin/env python3
"""M8f: OpenCV VideoCapture live Camera backend, GUI integration.

Tests:
  1. Headless OpenCV Camera recording smoke (--smoke-exit-after-opencv-
     camera-record --live-capture-output-dir <dir> --opencv-camera-device
     <pattern>): runs a full configure/open/start/wait/stop cycle
     in-process against a deterministic image-sequence built from the
     EXISTING aprilgrid_synthetic fixture PNGs (tests/fixtures/images/
     aprilgrid_synthetic), copied into a tempdir under the numeric pattern
     OpenCV's CAP_IMAGES backend requires -- no ffmpeg/gstreamer, no new
     binary fixture, no display required.
  2. Headless smoke with an invalid device (no matching frames): must fail
     with a structured, non-crashing error (non-zero exit), never a crash.
  3. Xvfb render-frame passes exercising --guided-camera-source-type
     live_camera_opencv with --live-capture-autorun (1280x800 and a 640px
     narrow layout), so the panel reaches a Finalized state and hands off
     into the existing image-folder guided workflow before the first frame
     renders. Requires Xvfb; skipped when xvfb-run is not installed.

The "OpenCV Live Camera option disabled when the capability is absent"
state was verified manually (not automated here) by configuring a second,
throwaway build with -DMSCAL_WITH_OPENCV_CAMERA_BACKEND=OFF, since building
a second GUI binary variant just for one assertion is disproportionate for
an automated gate; see docs/manual_validation/runs/
m8f_opencv_camera_backend.md for the screenshot and command. This mirrors
how MSCAL_WITH_NATIVE_FILE_DIALOGS' disabled path is handled in this repo.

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

FIXTURE_DIR = os.path.join(
    REPO, "tests", "fixtures", "images", "aprilgrid_synthetic"
)
FIXTURE_NAMES = [
    "aprilgrid_3x3.png",
    "aprilgrid_3x3_rot90.png",
    "aprilgrid_3x3_rot180.png",
    "aprilgrid_3x3_rot270.png",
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


def clean_default_managed_session(session_name: str) -> None:
    """Autorun has no --session-name flag, so every invocation writes to the
    same default managed workspace (/tmp/mscal/<session_name>/...); a
    recording is never overwritten (M8c), so back-to-back autoruns in this
    script must clear it first or the second would see a directory-
    collision failure instead of the state under test."""
    shutil.rmtree(os.path.join("/tmp/mscal", session_name), ignore_errors=True)


def make_image_sequence(tmp: str) -> str:
    """Copies the repo's existing aprilgrid_synthetic fixture PNGs into a
    tempdir renamed frame_0.png.. and returns the CAP_IMAGES pattern path."""
    src_dir = os.path.join(tmp, "src")
    os.makedirs(src_dir, exist_ok=True)
    for i, name in enumerate(FIXTURE_NAMES):
        shutil.copyfile(
            os.path.join(FIXTURE_DIR, name), os.path.join(src_dir, f"frame_{i}.png")
        )
    return os.path.join(src_dir, "frame_%d.png")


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
    if not os.path.isdir(FIXTURE_DIR):
        print(f"SKIP: fixture directory not found: {FIXTURE_DIR}")
        return 0

    with tempfile.TemporaryDirectory(prefix="mscal_m8f_e2e_") as tmp:
        device = make_image_sequence(tmp)

        # ------------------------------------------------------------------ #
        # Headless OpenCV Camera recording smoke (no display).
        # ------------------------------------------------------------------ #
        out_dir = os.path.join(tmp, "recording")
        r = run(
            [
                GUI_BINARY,
                "--smoke-exit-after-opencv-camera-record",
                "--live-capture-output-dir", out_dir,
                "--opencv-camera-device", device,
            ]
        )
        if r.returncode == 0 and "smoke-exit-after-opencv-camera-record: ok" in r.stdout:
            passes.append("--smoke-exit-after-opencv-camera-record: exit 0")
        else:
            errors.append(
                f"opencv-camera-record failed (exit={r.returncode})\n"
                f"  stdout: {r.stdout.strip()}\n"
                f"  stderr: {r.stderr.strip()}"
            )

        # Invalid device: no matching frames at all -- must fail cleanly.
        bogus_device = os.path.join(tmp, "does_not_exist", "frame_%d.png")
        r = run(
            [
                GUI_BINARY,
                "--smoke-exit-after-opencv-camera-record",
                "--live-capture-output-dir", os.path.join(tmp, "recording_invalid"),
                "--opencv-camera-device", bogus_device,
            ]
        )
        crash = check_no_imgui_crash(r, "opencv-camera-record invalid device")
        if r.returncode != 0 and crash is None:
            passes.append("--opencv-camera-device invalid source: fails cleanly")
        elif crash:
            errors.append(crash)
        else:
            errors.append(
                "opencv-camera-record with an invalid device unexpectedly "
                f"succeeded (exit={r.returncode})"
            )

        # ------------------------------------------------------------------ #
        # Xvfb: guided OpenCV Live Camera autorun to a Finalized handoff.
        # ------------------------------------------------------------------ #
        xvfb_run = shutil.which("xvfb-run")
        if xvfb_run is None:
            skips.append(
                "xvfb-run not found - opencv camera render-frame checks skipped\n"
                "       install with: sudo apt-get install xvfb"
            )
        else:
            clean_default_managed_session("camera-calibration")
            r = run(
                [
                    xvfb_run, "-a", GUI_BINARY,
                    "--window-size", "1280x800",
                    "--start-page", "camera",
                    "--guided-camera-source-type", "live_camera_opencv",
                    "--opencv-camera-device", device,
                    "--live-capture-autorun",
                    "--smoke-render-frames", "3",
                ],
                timeout=60,
            )
            crash = check_no_imgui_crash(r, "opencv Camera autorun render-frame")
            if r.returncode == 0 and crash is None:
                passes.append("xvfb opencv Camera autorun (3 frames): exit 0")
            elif crash:
                errors.append(crash)
            else:
                errors.append(
                    f"xvfb opencv Camera autorun failed (exit={r.returncode})\n"
                    f"  stdout: {r.stdout.strip()}\n"
                    f"  stderr: {r.stderr.strip()}"
                )

            # Narrow (640px) layout with an opencv-source autorun handoff.
            clean_default_managed_session("camera-calibration")
            r = run(
                [
                    xvfb_run, "-a", GUI_BINARY,
                    "--window-size", "640x800",
                    "--start-page", "camera",
                    "--guided-camera-source-type", "live_camera_opencv",
                    "--opencv-camera-device", device,
                    "--live-capture-autorun",
                    "--smoke-render-frames", "3",
                ],
                timeout=60,
            )
            crash = check_no_imgui_crash(r, "opencv Camera autorun narrow-layout")
            if r.returncode == 0 and crash is None:
                passes.append("xvfb opencv Camera autorun narrow 640px (3 frames): exit 0")
            elif crash:
                errors.append(crash)
            else:
                errors.append(
                    f"xvfb opencv Camera autorun narrow-layout failed (exit={r.returncode})\n"
                    f"  stdout: {r.stdout.strip()}\n"
                    f"  stderr: {r.stderr.strip()}"
                )

            clean_default_managed_session("camera-calibration")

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
