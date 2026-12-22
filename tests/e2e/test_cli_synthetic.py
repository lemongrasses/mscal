"""CLI end to end on rendered checkerboard images (synthetic evidence; no external data).

usage: test_cli_synthetic.py <path to mscal>
"""

import json
import os
import sys

from mscal_e2e import SKIP, Cli, check, slot_of

try:
    import cv2
    import numpy as np
except ImportError:
    print("python3 OpenCV not available; skipping")
    sys.exit(SKIP)

FX, FY, CX, CY = 500.0, 500.0, 320.0, 240.0
ROWS, COLS, SQ = 6, 9, 0.03


def board_texture():
    """The board and the map from its pixels to its plane [m]."""
    px, m = 40, 1
    tex = np.full(((ROWS + 1 + 2 * m) * px, (COLS + 1 + 2 * m) * px), 255, np.uint8)
    for r in range(ROWS + 1):
        for c in range(COLS + 1):
            if (r + c) % 2 == 0:
                tex[(r + m) * px:(r + m + 1) * px, (c + m) * px:(c + m + 1) * px] = 0
    s = SQ / px
    off = s * 0.5 - (1 + m) * SQ
    return tex, np.array([[s, 0, off], [0, s, off], [0, 0, 1]])


TEXTURE, TO_PLANE = board_texture()


def board_picture(R, t):
    """The board as the camera sees it, with the board's rotation and place in the camera."""
    K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1]])
    H = K @ np.column_stack([R[:, 0], R[:, 1], t]) @ TO_PLANE
    return cv2.warpPerspective(TEXTURE, H, (640, 480), flags=cv2.INTER_LINEAR, borderValue=128)


def render(folder, n=30, seed=4):
    rng = np.random.default_rng(seed)
    centre = np.array([(COLS - 1) * SQ / 2, (ROWS - 1) * SQ / 2, 0])
    b = 1.5 * SQ  # white border around the inner corners
    outline = np.array([[-b, -b, 0], [(COLS - 1) * SQ + b, -b, 0], [-b, (ROWS - 1) * SQ + b, 0], [(COLS - 1) * SQ + b, (ROWS - 1) * SQ + b, 0]])
    dirs = [(1, 1), (-1, -1), (1, -1), (-1, 1), (1, 0), (0, 1), (-1, 0), (0, -1)]
    for i in range(n):
        rvec = np.array([rng.uniform(-0.6, 0.6), rng.uniform(-0.6, 0.6), rng.uniform(-0.3, 0.3)])
        R, _ = cv2.Rodrigues(rvec)
        t = np.array([rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15), rng.uniform(0.5, 0.9)]) - R @ centre
        if i % 2 == 0:  # corners reach the outer band of the image (validator 1.2 radial_coverage)
            d = dirs[(i // 2) % 8]
            for _ in range(4):
                c = outline @ R.T + t
                u, v = FX * c[:, 0] / c[:, 2] + CX, FY * c[:, 1] / c[:, 2] + CY
                dx = 636 - u.max() if d[0] > 0 else 4 - u.min() if d[0] < 0 else 0.0
                dy = 476 - v.max() if d[1] > 0 else 4 - v.min() if d[1] < 0 else 0.0
                t = t + np.array([dx * c[:, 2].mean() / FX, dy * c[:, 2].mean() / FY, 0])
        cv2.imwrite(os.path.join(folder, f"{1000000000 + i * 50000000:019d}.png"), board_picture(R, t))


def step_state(cli):
    """(state, action, next) of the only workflow step: camera intrinsics of cam0."""
    plan = json.loads(cli("workflow", "--json"))
    check(len(plan["steps"]) == 1 and plan["steps"][0]["kind"] == "camera_intrinsics", plan)
    return plan["steps"][0]["state"], plan["steps"][0]["action"], plan["next"]


def main():
    cli = Cli(sys.argv[1], "synthetic")
    try:
        images = os.path.join(cli.root, "images")
        os.makedirs(images)
        render(images)
        cli("init", cli.ws, "--name", "synthetic")
        cli("sensor", "add", "cam0", "--role", "camera")
        check(step_state(cli) == ("needs_data", "import_data", 0), "workflow before data")
        out = cli("dataset", "import", images, "--reader", "image_folder", "--bind", "images=cam0")
        check("images (images, 30 items)" in out, out)
        check(cli("dataset", "check", "latest") == "unchanged", "dataset check")
        check(step_state(cli) == ("no_task", "create_task", 0), "workflow before the task")
        target = json.dumps({"type": "checkerboard", "rows": ROWS, "cols": COLS, "square_size_m": SQ})
        cli("task", "create", "--sensor", "cam0", "--dataset", "latest", "--set", f"target={target}",
            "--set", "max_detect_frames=0")
        check(step_state(cli) == ("not_run", "run_task", 0), "workflow before the run")

        cli("run", "latest")
        check(step_state(cli) == ("needs_validation", "validate", 0), "workflow after the run")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        fx = run["result"]["intrinsics"]["fx"]
        check(abs(fx - FX) < 5.0, f"fx {fx} far from {FX}")

        # Exploratory validation can never be adopted.
        cli("validate", "latest", "--exploratory")
        cli("adopt", "latest", "--yes", expect=1)

        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        check(step_state(cli) == ("ready_to_adopt", "adopt", 0), "workflow after validation")
        out = cli("adopt", "latest", "--yes", "--note", "e2e")
        check("adopted (event 1)" in out, out)
        check(step_state(cli) == ("active", "none", -1), "workflow after adoption")
        check("1/1 calibrations adopted" in cli("workflow"), "workflow text")
        status = cli("status", "--verify")
        check("state Adopted" in status, status)
        hist = cli("history")
        check("adopted #1" in hist and "acceptance  passed" in hist, hist)

        slot = slot_of(cli)
        exp_dir = os.path.join(cli.root, "export")
        out = cli("export", "--slot", slot, "--out", exp_dir)
        check(out.startswith("formal export"), out)
        for f in ("calibration.json", "camchain.yaml", "opencv_camera.yaml", "report.html"):
            check(os.path.exists(os.path.join(exp_dir, f)), f"missing {f}")
        with open(os.path.join(exp_dir, "calibration.json")) as f:
            doc = json.load(f)
        check(doc["status"] == "formal" and doc["provenance"]["run_id"] == run["id"], "export provenance")

        # Formally applying an impossible threshold invalidates the Active result but keeps it.
        cli("task", "acceptance", "latest", "--threshold", "rms_px=0.000001")
        status = cli("status")
        check("state Outdated — acceptance settings changed" in status and run["id"] in status, status)
        check(step_state(cli)[:2] == ("active_not_valid", "rerun"), "workflow after stricter acceptance")
        out = cli("export", "--slot", slot, "--out", os.path.join(cli.root, "export2"))
        check(out.startswith("DIAGNOSTIC"), out)

        # The run directory is sealed: run.json content hash present.
        check(len(run["content_sha256"]) == 64, "content hash")
        print("e2e_cli_synthetic: OK")
        return 0
    finally:
        cli.cleanup()


if __name__ == "__main__":
    sys.exit(main())
