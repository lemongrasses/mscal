#!/usr/bin/env python3
"""Generate tests/fixtures/target_observations/aprilgrid_synthetic.yaml.

Deterministic AprilGrid observations from a known pinhole camera. The grid is a
4x4 tag36h11 board (tag_size=0.088 m, tag_spacing=0.3). Object points are NOT
written: the camera-calibrate reader rebuilds them from target_config + the
global corner id (global_corner_id = tag_id * 4 + corner_k). We therefore only
emit each corner's global id and projected image coordinates.

No OpenCV dependency; run once and commit the YAML output.
"""

import math
from pathlib import Path


def skew(v):
    x, y, z = v
    return [[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]]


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


def aprilgrid_corners(tag_rows, tag_cols, tag_size, tag_spacing):
    """Return list of (global_id, (x, y, z)) matching the C++ builder."""
    pitch = tag_size * (1.0 + tag_spacing)
    corners = []
    for r in range(tag_rows):
        for c in range(tag_cols):
            tag_id = r * tag_cols + c
            x0 = c * pitch
            y0 = r * pitch
            tag_corners = [
                (x0, y0, 0.0),                          # k0 top-left
                (x0 + tag_size, y0, 0.0),               # k1 top-right
                (x0 + tag_size, y0 + tag_size, 0.0),    # k2 bottom-right
                (x0, y0 + tag_size, 0.0),               # k3 bottom-left
            ]
            for k, pt in enumerate(tag_corners):
                corners.append((tag_id * 4 + k, pt))
    return corners


def project(points, r, tvec, fx, fy, cx, cy):
    out = []
    for (ox, oy, oz) in points:
        xc = mat_vec(r, [ox, oy, oz])
        xc = [xc[0] + tvec[0], xc[1] + tvec[1], xc[2] + tvec[2]]
        u = fx * xc[0] / xc[2] + cx
        v = fy * xc[1] / xc[2] + cy
        out.append((u, v))
    return out


def emit_yaml(path):
    tag_rows, tag_cols = 4, 4
    tag_size, tag_spacing = 0.088, 0.3
    fx, fy, cx, cy = 500.0, 505.0, 320.0, 240.0

    corners = aprilgrid_corners(tag_rows, tag_cols, tag_size, tag_spacing)
    ids = [gid for gid, _ in corners]
    obj = [pt for _, pt in corners]
    cx_obj = sum(p[0] for p in obj) / len(obj)
    cy_obj = sum(p[1] for p in obj) / len(obj)
    centroid = [cx_obj, cy_obj, 0.0]

    rotations = [
        (0.04, 0.09, 0.00),
        (0.11, -0.07, 0.03),
        (-0.05, 0.13, -0.02),
        (0.16, 0.02, 0.05),
        (-0.09, -0.11, 0.04),
        (0.07, 0.18, -0.02),
        (0.13, -0.14, 0.07),
        (-0.03, 0.05, 0.09),
        (0.02, -0.04, -0.06),
    ]
    depths = [0.85, 0.92, 0.99, 0.88, 0.95, 1.02, 0.90, 0.97, 0.86]
    offsets = [
        (0.00, 0.00), (0.03, -0.02), (-0.02, 0.03), (0.04, 0.02),
        (-0.03, -0.03), (0.02, 0.04), (0.03, -0.02), (-0.02, 0.02),
        (0.01, 0.03),
    ]

    lines = [
        "schema: mscal.target_observations.v1",
        "sensor_id: camera:cam0",
        "detector_name: synthetic_fixture",
        "target_type: aprilgrid",
        "target_config:",
        "  aprilgrid_tag_family: tag36h11",
        f"  aprilgrid_tag_rows: {tag_rows}",
        f"  aprilgrid_tag_cols: {tag_cols}",
        f"  aprilgrid_tag_size_m: {tag_size}",
        f"  aprilgrid_tag_spacing: {tag_spacing}",
        f"frame_count: {len(rotations)}",
        f"successful_frame_count: {len(rotations)}",
        "failed_frame_count: 0",
        "observations:",
    ]

    for i, rvec in enumerate(rotations):
        r = rodrigues(rvec)
        z = depths[i]
        ox, oy = offsets[i]
        # Place the board centroid near the optical axis at depth z.
        rc = mat_vec(r, centroid)
        tvec = [ox - rc[0], oy - rc[1], z - rc[2]]
        image = project(obj, r, tvec, fx, fy, cx, cy)
        lines.append(f"  - frame_index: {i}")
        lines.append(f"    frame_path: /fixtures/synthetic/april_{i:04d}.bmp")
        lines.append(f"    timestamp_ns: {1000000 * (i + 1)}")
        lines.append("    target_type: aprilgrid")
        lines.append("    success: true")
        lines.append(f"    corner_count: {len(ids)}")
        lines.append("    corners:")
        for gid, (ux, uy) in zip(ids, image):
            lines.append(f"      - id: {gid}")
            lines.append(f"        image_x: {ux:.6f}")
            lines.append(f"        image_y: {uy:.6f}")

    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    out = Path(__file__).resolve().parent / "aprilgrid_synthetic.yaml"
    emit_yaml(out)
    print("wrote", out)


if __name__ == "__main__":
    main()
