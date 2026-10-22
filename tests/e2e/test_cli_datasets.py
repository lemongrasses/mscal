"""CLI end to end on real datasets under $MSCAL_DATASETS (skipped when unset).

Numeric limits here are REGRESSION GUARDS derived from runs recorded in
docs/evidence/camera_intrinsics.md, not product acceptance tolerances.

usage: test_cli_datasets.py <path to mscal>
"""

import os
import sys

from mscal_e2e import SKIP, Cli, check, slot_of

ROOT = os.environ.get("MSCAL_DATASETS", "")


def euroc(binary):
    ds = os.path.join(ROOT, "euroc", "calibration_datasets", "cam_april")
    if not os.path.isdir(ds):
        print("EuRoC cam_april not found; skipping that part")
        return
    cli = Cli(binary, "euroc")
    try:
        cli("init", cli.ws)
        cli("sensor", "add", "cam0", "--role", "camera")
        cli("dataset", "import", ds, "--bind", "cam0=cam0")
        cli("task", "create", "--sensor", "cam0", "--dataset", "latest", "--target", os.path.join(ds, "april_6x6.yaml"))
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        check(run["diagnostics"]["aprilgrid_border_probe"]["chosen"] == 2, "EuRoC grid has 2-bit tag borders")
        check(run["diagnostics"]["frames_with_target"] >= 150, "AprilGrid detection yield regressed")
        check(run["diagnostics"]["rms_px"] < 0.8, "RMS regressed (guard)")
        cli("validate", "latest")
        cli("adopt", "latest", "--yes")
        out = cli("export", "--slot", slot_of(cli), "--out", os.path.join(cli.root, "export"))
        check(out.startswith("formal export"), out)
        print(f"EuRoC cam_april: fx={run['result']['intrinsics']['fx']:.2f} rms={run['diagnostics']['rms_px']:.3f}")
    finally:
        cli.cleanup()


def tum(binary):
    ds = os.path.join(ROOT, "tum_vi", "extracted", "exported_euroc_512_16", "dataset-calib-cam1_512_16")
    tgt = os.path.join(ROOT, "tum_vi", "extracted", "reference", "april_6x6_80x80cm", "april_6x6_80x80cm.yaml")
    if not (os.path.isdir(ds) and os.path.exists(tgt)):
        print("TUM-VI calib-cam1 not found; skipping that part")
        return
    cli = Cli(binary, "tum")
    try:
        cli("init", cli.ws)
        cli("sensor", "add", "cam0", "--role", "camera")
        cli("dataset", "import", ds, "--bind", "cam0=cam0")
        cli("task", "create", "--sensor", "cam0", "--dataset", "latest", "--target", tgt, "--set", "camera_model=pinhole-equi")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        cam = run["result"]["intrinsics"]
        # Reference comparison (Kalibr result shipped with TUM-VI): fx 190.978, cx 254.932, cy 256.897.
        # Guards: principal point within 2 px; focal within 2% (equidistant focal/k1 trade-off).
        check(abs(cam["cx"] - 254.932) < 2.0 and abs(cam["cy"] - 256.897) < 2.0, f"principal point {cam}")
        check(abs(cam["fx"] / 190.978 - 1.0) < 0.02, f"focal {cam['fx']}")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        print(f"TUM-VI calib-cam1: fx={cam['fx']:.3f} cx={cam['cx']:.3f} cy={cam['cy']:.3f}")
    finally:
        cli.cleanup()


def own(binary):
    ds = os.path.join(ROOT, "own", "camera_checkerboard_smoke_002")
    if not os.path.isdir(ds):
        print("own checkerboard set not found; skipping that part")
        return
    cli = Cli(binary, "own")
    try:
        cli("init", cli.ws)
        cli("sensor", "add", "left", "--role", "camera")
        cli("dataset", "import", ds, "--reader", "image_folder", "--bind", "images=left")
        cli("task", "create", "--sensor", "left", "--dataset", "latest",
            "--set", 'target={"type":"checkerboard","rows":8,"cols":9,"square_size_m":0.06}',
            "--set", "max_detect_frames=0", "--set", "estimate_k3=true")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        check(len(run["result"]["distortion"]["coefficients"]) == 5, "k3 estimated")
        check(run["diagnostics"]["rms_px"] < 0.6, "RMS regressed (guard)")
        print(f"own smoke_002: fx={run['result']['intrinsics']['fx']:.2f} rms={run['diagnostics']['rms_px']:.3f}")
    finally:
        cli.cleanup()


def main():
    if not ROOT or not os.path.isdir(ROOT):
        print("MSCAL_DATASETS not set; skipping dataset end-to-end tests")
        return SKIP
    euroc(sys.argv[1])
    tum(sys.argv[1])
    own(sys.argv[1])
    print("e2e_cli_datasets: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
