"""Known-answer simulation of a camera and an IMU on one rigid body moving in front of a checkerboard (shared by the
system tests). Synthetic: a pinhole camera without distortion (test_cli_synthetic's), gravity along the board's +y.
"""

import math

import cv2
import numpy as np

from test_cli_synthetic import COLS, CX, CY, FX, FY, ROWS, SQ

K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1]])
R_CI_VEC = np.array([0.3, -0.2, 1.5])  # T_cam_imu rotation (Rodrigues), as tests/unit/test_camera_imu_area.cpp
T_CI = np.array([0.05, -0.03, 0.02])   # T_cam_imu translation [m]
G_W = np.array([0.0, 9.81, 0.0])       # gravity in the board frame


def rod(v):
    return cv2.Rodrigues(np.asarray(v, dtype=np.float64))[0]


def camera_pose(t):
    """Camera in the board frame (R_wc, p_wc): in front of the board, rotating about every axis."""
    tau = 2 * math.pi
    centre = np.array([4 * SQ, 2.5 * SQ, 0])
    p = centre + np.array([0.06 * math.sin(tau * 0.21 * t), 0.05 * math.sin(tau * 0.17 * t + 1),
                           -0.45 + 0.06 * math.sin(tau * 0.13 * t + 2)])
    R = rod([0.18 * math.sin(tau * 0.5 * t), 0.18 * math.sin(tau * 0.37 * t + 1), 0.3 * math.sin(tau * 0.29 * t + 2)])
    return R, p


def imu_at(t):
    """Gyro and specific force of the IMU rigidly attached to the camera (IMU axes)."""
    h = 1e-3
    Ra, pa = camera_pose(t - h)
    Rb, pb = camera_pose(t + h)
    R, p = camera_pose(t)
    w_c = cv2.Rodrigues(Ra.T @ Rb)[0].ravel() / (2 * h)
    pi_a, pi_b, pi = pa + Ra @ T_CI, pb + Rb @ T_CI, p + R @ T_CI
    acc_w = (pi_a + pi_b - 2 * pi) / (h * h)
    R_ci = rod(R_CI_VEC)
    return R_ci.T @ w_c, (R @ R_ci).T @ (acc_w - G_W)


def board_texture(px=40, m=1):
    tex = np.full(((ROWS + 1 + 2 * m) * px, (COLS + 1 + 2 * m) * px), 255, np.uint8)
    for r in range(ROWS + 1):
        for c in range(COLS + 1):
            if (r + c) % 2 == 0:
                tex[(r + m) * px:(r + m + 1) * px, (c + m) * px:(c + m + 1) * px] = 0
    s = SQ / px
    off = s * 0.5 - (1 + m) * SQ
    return tex, np.array([[s, 0, off], [0, s, off], [0, 0, 1]])  # texture pixel -> board metres (inner corner 0 at 0)


def render_pose(tex, A, R_wc, p_wc):
    R_cw, t = R_wc.T, -R_wc.T @ p_wc
    H = K @ np.column_stack([R_cw[:, 0], R_cw[:, 1], t]) @ A
    return cv2.warpPerspective(tex, H, (640, 480), flags=cv2.INTER_LINEAR, borderValue=128)
