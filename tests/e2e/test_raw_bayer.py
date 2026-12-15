"""Raw Bayer recordings, system test with a known answer (synthetic evidence, replay only; no hardware).

A rendered calibration recording (pinhole fx = fy = 500, c = (320, 240)) is seen by a simulated colour sensor: unequal
channel responses (no white balance) and noise, one colour filter per pixel. The same exposures are stored as mono8
(the luma of a perfect three-sensor camera), as an 8-bit BGGR mosaic, as the same mosaic converted to BGR at capture
(what mscal did before), and as a 12-bit RGGB mosaic. Each goes through the
whole chain: replay -> record -> check -> import -> camera intrinsics.

Checked: the recorded files are byte-identical to the source and one-channel; the pixel format is in capture.json,
sensor.yaml and the dataset record; intrinsics from the mosaics agree with the mono recording's and with the truth
(limits fixed before the first run: 1 px between mosaic and mono, 2.5 px = 0.5 % to the truth, for fx, fy, cx, cy; the
reprojection RMS below 0.3 px); converting when reading gives what converting at capture gave (within 0.1 px, added
after a 12-seed run: at most 0.03 px, while both are ~0.8 px from mono, the cost of demosaicing pixel-sharp renders);
a mosaic whose format statement is missing is refused, not read as gray.

usage: test_raw_bayer.py <path to mscal>
"""

import glob
import json
import os
import shutil
import subprocess
import sys

from mscal_e2e import SKIP, Cli, check

try:
    import cv2
    import numpy as np
except ImportError:
    print("python3 OpenCV not available; skipping")
    sys.exit(SKIP)
from test_cli_synthetic import COLS, CX, CY, FX, FY, ROWS, SQ, render  # noqa: E402

RESPONSE = (0.45, 0.95, 0.70)  # sensor response to the (gray) board in B, G, R: unbalanced, as raw sensors are
SITES = {"rggb": "RGGB", "bggr": "BGGR"}


def expose(gray, rng, bits, pattern=None):
    """The sensor's values: response x scene + noise, quantised once per pixel."""
    top = (1 << bits) - 1
    scene = gray.astype(np.float64) / 255.0 * top
    planes = [np.clip(np.round(scene * r + rng.normal(0, 0.006 * top, gray.shape)), 0, top) for r in RESPONSE]
    dtype = np.uint8 if bits == 8 else np.uint16
    if pattern is None:
        return np.clip(np.round(0.114 * planes[0] + 0.587 * planes[1] + 0.299 * planes[2]), 0, top).astype(dtype)
    out = np.zeros(gray.shape, dtype)
    for k, c in enumerate(SITES[pattern]):
        y, x = k // 2, k % 2
        out[y::2, x::2] = planes["BGR".index(c)][y::2, x::2]
    return out


def write_dataset(root, frames, pixel_format, bits, pattern, at_capture=False):
    rng = np.random.default_rng(11)
    data = os.path.join(root, "mav0", "cam0", "data")
    os.makedirs(data)
    with open(os.path.join(root, "mav0", "cam0", "data.csv"), "w") as f:
        f.write("#timestamp [ns],filename\n")
        for p in frames:
            t = int(os.path.splitext(os.path.basename(p))[0])
            img = expose(cv2.imread(p, cv2.IMREAD_GRAYSCALE), rng, bits, pattern)
            if at_capture:
                img = cv2.cvtColor(img, cv2.COLOR_BayerRG2BGR)  # bggr, as OpenCV names it
            cv2.imwrite(os.path.join(data, f"{t}.png"), img)
            f.write(f"{t},{t}.png\n")
    with open(os.path.join(root, "mav0", "cam0", "sensor.yaml"), "w") as f:
        f.write(f"sensor_type: camera\npixel_format: {pixel_format}\nsource_pixel_format: simulated\n")


def blob(path):
    with open(path, "rb") as f:
        return f.read()


def main():
    cli = Cli(sys.argv[1], "raw_bayer")
    try:
        frames_dir = os.path.join(cli.root, "frames")
        os.makedirs(frames_dir)
        render(frames_dir)
        frames = sorted(glob.glob(os.path.join(frames_dir, "*.png")))
        cli("init", cli.ws, "--name", "raw")
        target = json.dumps({"type": "checkerboard", "rows": ROWS, "cols": COLS, "square_size_m": SQ})
        results = {}
        for name, pixel_format, bits, pattern in (("mono", "mono8", 8, None), ("bggr8", "bayer_bggr8", 8, "bggr"),
                                                  ("capture", "bgr8", 8, "bggr"),
                                                  ("rggb12", "bayer_rggb12", 12, "rggb")):
            src, rec = os.path.join(cli.root, "src_" + name), os.path.join(cli.root, "rec_" + name)
            write_dataset(src, frames, pixel_format, bits, pattern, at_capture=name == "capture")
            cli("record", "--replay", src, "--reader", "euroc_asl", "--out", rec, "--time-base", "device", "--min-free-mb", "0")
            cli("record", "check", rec)
            with open(os.path.join(rec, "capture.json")) as f:
                man = json.load(f)
            check(man["schema"] == "mscal.capture/3" and man["streams"][0]["pixel_format"] == pixel_format, man["streams"])
            check(man["streams"][0]["source_pixel_format"] == "simulated", man["streams"])
            files = sorted(os.listdir(os.path.join(src, "mav0", "cam0", "data")))
            check(files == sorted(os.listdir(os.path.join(rec, "mav0", "cam0", "data"))) and len(files) == len(frames), files)
            for n in files:
                check(blob(os.path.join(src, "mav0", "cam0", "data", n)) == blob(os.path.join(rec, "mav0", "cam0", "data", n)), n)
            stored = cv2.imread(os.path.join(rec, "mav0", "cam0", "data", files[0]), cv2.IMREAD_UNCHANGED)
            check(stored.ndim == (3 if name == "capture" else 2) and stored.dtype == (np.uint8 if bits == 8 else np.uint16), (name, stored.shape, stored.dtype))
            cli("sensor", "add", "cam_" + name, "--role", "camera")
            cli("dataset", "import", rec, "--reader", "euroc_asl", "--bind", f"cam0=cam_{name}")
            cli("task", "create", "--sensor", "cam_" + name, "--dataset", "latest", "--set", f"target={target}", "--set", "max_detect_frames=0")
            cli("run", "latest")
            run = cli.latest_run()
            check(run["status"] == "succeeded", run["message"])
            k = run["result"]["intrinsics"]
            results[name] = np.array([k["fx"], k["fy"], k["cx"], k["cy"]])
            rms = run["result"]["rms_reprojection_px"]
            print(f"{name:7s} fx fy cx cy = {np.round(results[name], 3)}  rms {rms}")
            check(np.all(np.abs(results[name] - [FX, FY, CX, CY]) < 2.5), (name, results[name]))
            check(rms < 0.3, (name, rms))
        for name in ("bggr8", "rggb12"):
            d = np.abs(results[name] - results["mono"])
            check(np.all(d < 1.0), (name, d))
            print(f"{name}: differs from mono by at most {d.max():.3f} px")
        d = np.abs(results["bggr8"] - results["capture"])
        check(np.all(d < 0.1), d)
        print(f"converted when read vs at capture: at most {d.max():.3f} px")
        # Without its format statement the mosaic would look like a gray image: refused instead.
        lost = os.path.join(cli.root, "lost")
        shutil.copytree(os.path.join(cli.root, "rec_bggr8"), lost)
        os.remove(os.path.join(lost, "mav0", "cam0", "sensor.yaml"))
        p = subprocess.run([cli.binary, "dataset", "import", lost, "--reader", "euroc_asl", "--bind", "cam0=cam_bggr8"],
                           env=dict(os.environ, MSCAL_WORKSPACE=cli.ws), capture_output=True, text=True)
        check(p.returncode != 0 and "data.pixel_format" in p.stdout + p.stderr, p.stdout + p.stderr)
        print("e2e_raw_bayer: OK")
        return 0
    finally:
        cli.cleanup()


if __name__ == "__main__":
    sys.exit(main())
