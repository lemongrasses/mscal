"""What a ground vehicle's motion can tell about a LiDAR-IMU mounting: a linear covariance calculation.

Not a calibration and not part of mscal: no data is read. Simulated motion only, linearised at the true
answer with R_lidar_imu = I. Body axes: x forward, y left, z up. Two measurements every 0.5 s, white noise:
  rate   d = theta x w + b_g + wdot dt                                       (LiDAR odometry rate vs gyro)
  accel  d = theta x f + (wdot x + w x w x) r - R_wb^T dg + b_a + fdot dt    (odometry acceleration vs accelerometer)
Unknowns: theta (mounting angles), r (lever arm), b_g, b_a, dg (gravity in the odometry world), dt. The attitude is
taken as known from the odometry. Noise: --rate-std, --accel-std. Their defaults follow docs/evidence/lidar_imu.md:
0.012 rad/s per 0.1 s pair, i.e. 0.0054 over 0.5 s if independent; 0.047 m/s velocity residual over 0.5 s, i.e. 0.094 m/s^2.
Systematic errors (scale, timing, vibration, odometry drift) are NOT in it, so the numbers are lower bounds:
large means "cannot be determined", small does not mean "will be that good".

usage: python3 -I scripts/bench/lidar_imu_vehicle_observability.py [--duration 120]
"""
import argparse

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--duration", type=float, default=120.0)
ap.add_argument("--rate-std", type=float, default=0.0054)
ap.add_argument("--accel-std", type=float, default=0.094)
args = ap.parse_args()
G, H, STEP = 9.81, 0.01, 0.5


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def sines(t, rms, freqs, phase):
    s = sum(np.sin(2 * np.pi * f * t + phase + 1.7 * i) for i, f in enumerate(freqs))
    return s * rms / np.sqrt(np.mean(s**2)) if rms > 0 else 0 * t


def drive(yaw_rate, speed_change, wobble=0.0, slope_deg=0.0):
    """yaw_rate, wobble: RMS [rad/s]; speed_change: RMS of the forward acceleration [m/s^2]."""
    t = np.arange(0, args.duration, H)
    d = lambda x: np.gradient(x, H, axis=0)
    yaw = np.cumsum(sines(t, yaw_rate, (0.05, 0.13), 0.3)) * H
    v = 1.5 + np.cumsum(sines(t, speed_change, (0.11, 0.23), 1.0)) * H
    ramp = np.radians(slope_deg) * 0.5 * (1 + np.tanh(3 * np.sin(2 * np.pi * t / 40)))  # on and off a ramp
    roll = np.cumsum(sines(t, wobble, (0.7, 1.1), 0.5)) * H
    pitch = np.cumsum(sines(t, wobble, (0.6, 1.3), 2.0)) * H - ramp
    R = np.array([rot(*a) for a in zip(roll, pitch, yaw)])
    dR = d(R)
    w = np.array([[(m := r.T @ q)[2, 1], m[0, 2], m[1, 0]] for r, q in zip(R, dR)])
    acc = d(R[:, :, 0] * v[:, None])
    f = np.einsum("nji,nj->ni", R, acc + np.array([0, 0, G]))
    wd, fd = d(w), d(f)
    k = slice(100, -100, int(STEP / H))
    return R[k], w[k], wd[k], f[k], fd[k]


def information(motion):
    N = np.zeros((16, 16))  # theta 0:3, r 3:6, b_g 6:9, b_a 9:12, dg 12:15, dt 15
    for R, w, wd, f, fd in zip(*motion):
        A = np.zeros((3, 16))
        A[:, 0:3], A[:, 6:9], A[:, 15] = -skew(w), np.eye(3), wd
        B = np.zeros((3, 16))
        B[:, 0:3], B[:, 3:6] = -skew(f), skew(wd) + skew(w) @ skew(w)
        B[:, 9:12], B[:, 12:15], B[:, 15] = np.eye(3), -R.T, fd
        N += A.T @ A / args.rate_std**2 + B.T @ B / args.accel_std**2
    return N


def std(N, priors=()):
    N = N.copy()
    for i, s in priors:
        N[i, i] += 1 / s**2
    # A very weak prior on everything (100 rad, m, ...) keeps N invertible: an undetermined direction shows as "none".
    s = np.sqrt(np.diag(np.linalg.inv(N + np.eye(16) * 1e-4)))
    return np.r_[np.degrees(s[0:3]), s[3:6] * 100, s[15] * 1e3, s[11]]


G_KNOWN = [(14, 1e-3)]            # |g| fixed
HEIGHT = [(5, 0.01)]              # vertical lever arm from two heights, 1 cm
CASES = [("flat, yaw 0.19 rad/s, gentle speed changes 0.2 m/s2", dict(yaw_rate=0.19, speed_change=0.2)),
         ("flat, yaw 0.5, speed changes 0.2", dict(yaw_rate=0.5, speed_change=0.2)),
         ("flat, yaw 0.5, speed changes 0.7", dict(yaw_rate=0.5, speed_change=0.7)),
         ("roll/pitch 0.05 rad/s, yaw 0.19, 0.2", dict(yaw_rate=0.19, speed_change=0.2, wobble=0.05)),
         ("roll/pitch 0.05 rad/s, yaw 0.5, 0.7", dict(yaw_rate=0.5, speed_change=0.7, wobble=0.05)),
         ("10 deg ramp on and off, yaw 0.5, 0.7", dict(yaw_rate=0.5, speed_change=0.7, slope_deg=10)),
         ("all axes 0.5 rad/s", dict(yaw_rate=0.5, speed_change=0.7, wobble=0.5))]
print(f"{'':54}{'roll':>7}{'pitch':>7}{'yaw':>7} deg {'x':>7}{'y':>7}{'z':>7} cm {'dt':>6} ms {'b_az':>7} m/s2")
for name, c in CASES:
    N = information(drive(**c))
    for label, pr in (("", ()), ("  + |g| fixed", G_KNOWN), ("  + |g| fixed + heights", G_KNOWN + HEIGHT)):
        s = std(N, pr)
        big = [20, 20, 20, 100, 100, 100, 100, 1]
        c_ = [("none" if x > b else f"{x:.2f}") for x, b in zip(s, big)]
        print(f"{name + label if not label else label:54}{c_[0]:>7}{c_[1]:>7}{c_[2]:>7}     {c_[3]:>7}{c_[4]:>7}{c_[5]:>7}    {c_[6]:>6}    {c_[7]:>7}")
