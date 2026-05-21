#!/usr/bin/env python3
"""Generate tests/fixtures/target_observations/checkerboard_calibration_synthetic.yaml.

Deterministic checkerboard observations from a known pinhole camera (8 views).
No OpenCV dependency; run once and commit the YAML output.
"""

import math
import os
from pathlib import Path


def skew(v):
    x, y, z = v
    return [
        [0.0, -z, y],
        [z, 0.0, -x],
        [-y, x, 0.0],
    ]


def mat_vec(m, v):
    return [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]


def mat_mul(a, b):
    out = [[0.0, 0.0, 0.0] for _ in range(3)]
    for i in range(3):
        for j in range(3):
            for k in range(3):
                out[i][j] += a[i][k] * b[k][j]
    return out


def rodrigues(rvec):
    theta = math.sqrt(sum(x * x for x in rvec))
    if theta < 1e-12:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    k = [x / theta for x in rvec]
    kx = skew(k)
    kx2 = mat_mul(kx, kx)
    s = math.sin(theta)
    c = math.cos(theta)
    r = [[0.0, 0.0, 0.0] for _ in range(3)]
    for i in range(3):
        for j in range(3):
            ident = 1.0 if i == j else 0.0
            r[i][j] = ident + s * kx[i][j] + (1.0 - c) * kx2[i][j]
    return r


def project_board(board, rvec, tvec, fx, fy, cx, cy):
    r = rodrigues(rvec)
    image = []
    for ox, oy, oz in board:
        xc = mat_vec(r, [ox, oy, oz])
        xc[0] += tvec[0]
        xc[1] += tvec[1]
        xc[2] += tvec[2]
        u = fx * xc[0] / xc[2] + cx
        v = fy * xc[1] / xc[2] + cy
        image.append((u, v))
    return image


def emit_yaml(path, num_views):
    rows, cols = 7, 10
    square = 0.04
    fx, fy, cx, cy = 500.0, 505.0, 320.0, 240.0
    board = []
    for r in range(rows):
        for c in range(cols):
            board.append((c * square, r * square, 0.0))

    rotations = [
        (0.05, 0.10, 0.00),
        (0.12, -0.08, 0.04),
        (-0.06, 0.14, -0.03),
        (0.18, 0.02, 0.06),
        (-0.10, -0.12, 0.05),
        (0.08, 0.20, -0.02),
        (0.15, -0.15, 0.08),
        (-0.04, 0.06, 0.10),
    ]
    translations = [
        (0.00, 0.00, 0.45),
        (0.04, -0.02, 0.50),
        (-0.03, 0.05, 0.55),
        (0.06, 0.03, 0.60),
        (-0.05, -0.04, 0.52),
        (0.02, 0.06, 0.58),
        (0.05, -0.03, 0.62),
        (-0.02, 0.04, 0.48),
    ]

    lines = [
        "schema: mscal.target_observations.v1",
        "sensor_id: camera:cam0",
        "detector_name: synthetic_fixture",
        "target_type: checkerboard",
        "target_config:",
        f"  checkerboard_rows: {rows}",
        f"  checkerboard_cols: {cols}",
        f"  square_size: {square}",
        f"frame_count: {num_views}",
        f"successful_frame_count: {num_views}",
        "failed_frame_count: 0",
        "observations:",
    ]

    pairs = list(zip(rotations, translations))[:num_views]
    for i, (rvec, tvec) in enumerate(pairs):
        image = project_board(board, rvec, tvec, fx, fy, cx, cy)
        lines.append(f"  - frame_index: {i}")
        lines.append(f"    frame_path: /fixtures/synthetic/frame_{i:04d}.bmp")
        lines.append(f"    timestamp_ns: {1000000 * (i + 1)}")
        lines.append("    target_type: checkerboard")
        lines.append("    success: true")
        lines.append(f"    corner_count: {len(board)}")
        lines.append("    corners:")
        for idx, ((ox, oy, oz), (ux, uy)) in enumerate(zip(board, image)):
            row = idx // cols
            col = idx % cols
            lines.append(f"      - id: {idx}")
            lines.append(f"        row: {row}")
            lines.append(f"        col: {col}")
            lines.append(f"        image_x: {ux:.6f}")
            lines.append(f"        image_y: {uy:.6f}")
            lines.append(f"        object_x: {ox:.6f}")
            lines.append(f"        object_y: {oy:.6f}")
            lines.append("        object_z: 0.0")

    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    num_views = int(os.environ.get("NUM_VIEWS", "8"))
    parent = Path(__file__).resolve().parent
    if num_views == 3:
        out = parent / "checkerboard_calibration_three_views.yaml"
    else:
        out = parent / "checkerboard_calibration_synthetic.yaml"
    emit_yaml(out, num_views)
    print("wrote", out)


if __name__ == "__main__":
    main()
