#!/usr/bin/env python3
"""Print or run the three-step real checkerboard camera smoke pipeline.

Reads a simple YAML manifest (no PyYAML dependency). Default: dry-run only.
"""

import argparse
import os
import subprocess
import sys


REQUIRED_TOP = (
    "dataset_type",
    "sensor_id",
    "images",
    "output_root",
)

REQUIRED_CHECKERBOARD = (
    "inner_rows",
    "inner_cols",
    "square_size_m",
)

REQUIRED_IMAGE = (
    "width",
    "height",
)

TOP_LEVEL_KEYS = set(REQUIRED_TOP) | {
    "timestamp_source",
    "timestamp_file",
}


def _strip_quotes(value):
    value = value.strip()
    if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
        return value[1:-1]
    return value


def load_manifest(path):
    """Parse a flat/nested manifest without external YAML libraries."""
    top = {}
    sections = {}
    section = None

    with open(path, encoding="utf-8") as f:
        for raw in f:
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            if line.endswith(":") and ":" not in line[:-1]:
                section = line[:-1].strip()
                sections[section] = {}
                continue
            if ":" not in line:
                raise ValueError("invalid manifest line: " + raw.rstrip())
            key, value = line.split(":", 1)
            key = key.strip()
            value = _strip_quotes(value.strip())
            if section is not None and key in TOP_LEVEL_KEYS:
                section = None
            if section is None:
                top[key] = value
            else:
                sections[section][key] = value

    top.update(sections)
    return top


def _require(data, key, label):
    if key not in data or str(data[key]).strip() == "":
        raise ValueError("manifest missing " + label + ": " + key)
    return str(data[key]).strip()


def validate_manifest(data):
    for key in REQUIRED_TOP:
        _require(data, key, "field")
    cb = data.get("checkerboard")
    if not isinstance(cb, dict):
        raise ValueError("manifest missing section: checkerboard")
    for key in REQUIRED_CHECKERBOARD:
        if key not in cb or str(cb[key]).strip() == "":
            raise ValueError("manifest missing checkerboard." + key)
    img = data.get("image")
    if not isinstance(img, dict):
        raise ValueError("manifest missing section: image")
    for key in REQUIRED_IMAGE:
        if key not in img or str(img[key]).strip() == "":
            raise ValueError("manifest missing image." + key)


def build_commands(data, mscal_cli):
    sensor_id = _require(data, "sensor_id", "field")
    images = _require(data, "images", "field")
    output_root = _require(data, "output_root", "field")
    cb = data["checkerboard"]
    img = data["image"]
    inner_rows = cb["inner_rows"]
    inner_cols = cb["inner_cols"]
    square_size = cb["square_size_m"]
    width = img["width"]
    height = img["height"]

    inspect_out = os.path.join(output_root, "inspect")
    detection_out = os.path.join(output_root, "detection")
    calibration_out = os.path.join(output_root, "calibration")
    observations = os.path.join(detection_out, "target_observations.yaml")

    inspect_cmd = [
        mscal_cli,
        "inspect-dataset",
        "--images",
        images,
        "--image-format",
        "image_folder",
        "--sensor-id",
        sensor_id,
        "--out",
        inspect_out,
    ]
    ts_source = str(data.get("timestamp_source", "none")).strip()
    ts_file = str(data.get("timestamp_file", "")).strip()
    if ts_source == "sidecar_csv":
        if not ts_file:
            raise ValueError(
                "timestamp_source sidecar_csv requires timestamp_file")
        inspect_cmd.extend([
            "--timestamp-source",
            "sidecar_csv",
            "--timestamp-file",
            ts_file,
        ])

    detect_cmd = [
        mscal_cli,
        "detect-targets-debug",
        "--images",
        images,
        "--image-format",
        "image_folder",
        "--sensor-id",
        sensor_id,
        "--target",
        "checkerboard",
        "--checkerboard-rows",
        inner_rows,
        "--checkerboard-cols",
        inner_cols,
        "--square-size",
        square_size,
        "--detector",
        "opencv_checkerboard",
        "--out",
        detection_out,
    ]

    calibrate_cmd = [
        mscal_cli,
        "camera-calibrate",
        "--observations",
        observations,
        "--image-width",
        width,
        "--image-height",
        height,
        "--sensor-id",
        sensor_id,
        "--solver",
        "opencv_pinhole",
        "--camera-model",
        "pinhole",
        "--profile",
        "default",
        "--out",
        calibration_out,
    ]

    return [inspect_cmd, detect_cmd, calibrate_cmd]


def format_command(argv):
    return " ".join(_shell_quote(a) for a in argv)


def _shell_quote(arg):
    if not arg:
        return "''"
    if all(c.isalnum() or c in "/._-:" for c in arg):
        return arg
    return "'" + arg.replace("'", "'\"'\"'") + "'"


def main():
    parser = argparse.ArgumentParser(
        description="Real checkerboard camera smoke workflow (dry-run or execute).")
    parser.add_argument(
        "--manifest",
        required=True,
        help="Path to camera_checkerboard_dataset.yaml manifest",
    )
    parser.add_argument(
        "--mscal-cli",
        default=os.environ.get("MSCAL_CLI", "mscal-cli"),
        help="Path to mscal-cli binary (default: $MSCAL_CLI or mscal-cli)",
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Run commands; default prints them only",
    )
    args = parser.parse_args()

    try:
        data = load_manifest(args.manifest)
        validate_manifest(data)
        commands = build_commands(data, args.mscal_cli)
    except (OSError, ValueError) as exc:
        print("error: " + str(exc), file=sys.stderr)
        return 2

    labels = ("inspect", "detect-targets-debug", "camera-calibrate")
    for label, cmd in zip(labels, commands):
        print("# Step: " + label)
        print(format_command(cmd))
        print()
        if args.execute:
            print(">> running:", format_command(cmd), flush=True)
            result = subprocess.run(cmd)
            if result.returncode != 0:
                print("failed at step " + label + " (exit " +
                      str(result.returncode) + ")", file=sys.stderr)
                return result.returncode

    return 0


if __name__ == "__main__":
    sys.exit(main())
