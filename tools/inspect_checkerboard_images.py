#!/usr/bin/env python3
"""Manual diagnostics: per-image grayscale stats for checkerboard smoke datasets.

Requires OpenCV (cv2) for PNG decode; uses only the standard library otherwise
for file size and path listing. Not used in CI.
"""

import argparse
import sys
from pathlib import Path
from typing import Optional, Set


def parse_name_list(value: Optional[str]) -> Set[str]:
    if not value:
        return set()
    return {part.strip() for part in value.split(",") if part.strip()}


def tag_for(name, detected, failed, weak):
    tags = []
    if name in detected:
        tags.append("detected")
    if name in failed:
        tags.append("failed")
    if name in weak:
        tags.append("weak_reprojection")
    return ",".join(tags) if tags else "-"


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Print per-image metadata for checkerboard folder diagnostics."
    )
    parser.add_argument("image_dir", type=Path, help="Directory of image files")
    parser.add_argument(
        "--detected",
        default="",
        help="Comma-separated filenames counted as detected",
    )
    parser.add_argument(
        "--failed",
        default="",
        help="Comma-separated filenames counted as detection failures",
    )
    parser.add_argument(
        "--weak-reprojection",
        default="",
        help="Comma-separated filenames with high reprojection error",
    )
    args = parser.parse_args()

    image_dir = args.image_dir
    if not image_dir.is_dir():
        print(f"error: not a directory: {image_dir}", file=sys.stderr)
        return 2

    try:
        import cv2  # type: ignore
        import numpy as np  # type: ignore
    except ImportError:
        print(
            "error: OpenCV (cv2) required to decode images; install opencv-python "
            "or run in the mscal build environment.",
            file=sys.stderr,
        )
        return 2

    detected = parse_name_list(args.detected)
    failed = parse_name_list(args.failed)
    weak = parse_name_list(args.weak_reprojection)

    names = sorted(
        p.name
        for p in image_dir.iterdir()
        if p.is_file() and p.suffix.lower() in {".png", ".jpg", ".jpeg", ".bmp"}
    )

    print(
        "filename\twidth\theight\tbytes\tmin\tmax\tmean\tstddev\ttags"
    )
    for name in names:
        path = image_dir / name
        raw = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if raw is None:
            print(
                f"{name}\t-\t-\t{path.stat().st_size}\t-\t-\t-\t-\tunreadable"
            )
            continue
        h, w = raw.shape[:2]
        mean = float(np.mean(raw))
        stddev = float(np.std(raw))
        tags = tag_for(name, detected, failed, weak)
        print(
            f"{name}\t{w}\t{h}\t{path.stat().st_size}\t{int(raw.min())}\t"
            f"{int(raw.max())}\t{mean:.2f}\t{stddev:.2f}\t{tags}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
