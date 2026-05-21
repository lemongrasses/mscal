#!/usr/bin/env python3
"""Regenerate tests/fixtures/imu_allan/matlab_reference_input.csv.

Deterministic analytic IMU sequence for MATLAB Allan parity. No random
number generators — every sample is a closed-form function of the index
so MATLAB and any other tool read identical values from the CSV.

Layout (mscal M1 canonical):
  t, wx, wy, wz, ax, ay, az

  t   : seconds, uniform dt
  gyro: rad/s — small multi-tone + slow drift (physically plausible)
  accel: m/s^2 — gravity on z plus small multi-tone on all axes

Default: 8192 samples at 100 Hz (dt = 0.01 s, ~81.9 s duration).
"""

import math
import os
import sys

# Fixture parameters (keep in sync with generate_matlab_allan_golden.m comments).
N_SAMPLES = 8192
DT_S = 0.01
G0 = 9.80665  # nominal gravity on z (m/s^2)


def sample_at(i):
    t = i * DT_S
    # Gyro: rad/s — distinct spectra per axis so fits are independent.
    wx = 0.0020 * math.sin(2.0 * math.pi * 0.37 * t) + 0.0005 * math.sin(
        2.0 * math.pi * 7.1 * t
    ) + 1.0e-5 * t
    wy = 0.0015 * math.sin(2.0 * math.pi * 0.41 * t + 0.7) + 0.0008 * math.cos(
        2.0 * math.pi * 5.3 * t
    ) - 8.0e-6 * t
    wz = 0.0018 * math.cos(2.0 * math.pi * 0.29 * t) + 0.0004 * math.sin(
        2.0 * math.pi * 11.0 * t
    ) + 5.0e-6 * math.sin(2.0 * math.pi * 0.05 * t)

    # Accel: m/s^2 — static gravity + small motion on x/y, modulation on z.
    ax = 0.03 * math.sin(2.0 * math.pi * 0.23 * t) + 0.01 * math.cos(
        2.0 * math.pi * 3.7 * t
    )
    ay = 0.025 * math.cos(2.0 * math.pi * 0.31 * t + 1.1) + 0.008 * math.sin(
        2.0 * math.pi * 4.1 * t
    )
    az = G0 + 0.02 * math.sin(2.0 * math.pi * 0.17 * t) + 0.005 * math.cos(
        2.0 * math.pi * 2.9 * t
    )
    return t, wx, wy, wz, ax, ay, az


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    out_path = os.path.join(here, "matlab_reference_input.csv")
    with open(out_path, "w", encoding="utf-8", newline="\n") as f:
        f.write("t,wx,wy,wz,ax,ay,az\n")
        for i in range(N_SAMPLES):
            t, wx, wy, wz, ax, ay, az = sample_at(i)
            f.write(
                f"{t:.9f},{wx:.12e},{wy:.12e},{wz:.12e},"
                f"{ax:.12e},{ay:.12e},{az:.12e}\n"
            )
    print(f"wrote {out_path} ({N_SAMPLES} rows, dt={DT_S} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
