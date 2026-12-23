"""Does the turning error between two pictures follow the net angle turned or the time between them? Step 1 of docs/evidence/camera_imu_error_growth.md; classes and limits are fixed there.
usage: e40_angle_or_time.py <rig1|rig2|rig3|keep13|whole21>"""
import sys
import numpy as np
from scipy.stats import rankdata
from scipy.spatial.transform import Rotation as Rot
import e39_error_growth as G
from e38_neighbours import calibration
APART = (1, 2, 3, 5, 7, 10, 14, 20, 28, 40, 57, 80, 113, 160); ANGLE = (0, 2, 5, 10, 181); TIME = (0, .25, 1, 3, 8.1); FEW = 100

def partial(e, a, b):  # rank correlation of e with a, b held
    r = np.corrcoef([rankdata(v) for v in (e, a, b)]); return (r[0, 1] - r[0, 2] * r[1, 2]) / np.sqrt((1 - r[0, 2] ** 2) * (1 - r[1, 2] ** 2)), r[1, 2]

if __name__ == "__main__":
    name = sys.argv[1]; sim = name in G.TRUTH; G.APART = tuple(.05 * k for k in APART); S = G.Session(name)
    R, b, shift = calibration(G.TRUTH[name] if sim else f"build/runs/m/{name}.json", (.001, -.001, .001) if sim else (0, 0, 0)); S.imu[:, 1:4] -= b
    q = G.from_gyro(S, R).turning(np.zeros(3), np.zeros(3), shift); c = S.turning(S.solve(S.px, 1.)); err = np.degrees((Rot.from_rotvec(c).inv() * Rot.from_rotvec(q)).magnitude()); turn = np.degrees(np.linalg.norm(q, axis=1)); dt = S.t[S.J] - S.t[S.I]
    n = np.array([len(x) for x in S.X]); whole = (n[S.I] == 144) & (n[S.J] == 144); print(f"{name}: {len(S.t)} pictures, {S.dropped} left out, {len(err)} pairs, {whole.sum()} of whole boards")
    for title, m in (("all boards", np.ones(len(err), bool)), ("whole boards", whole)):
        e, a, t = err[m], turn[m], dt[m]; print(f" {title}: middle error, deg (pairs); 8 s apart: {np.median(e[t > 7.9]):.3f}\n  {'turned':>10s} " + " ".join(f"{lo:g} to {hi:g} s".rjust(16) for lo, hi in zip(TIME, TIME[1:])))
        for lo, hi in zip(ANGLE, ANGLE[1:]):
            row = [(e[(a >= lo) & (a < hi) & (t >= u) & (t < v)]) for u, v in zip(TIME, TIME[1:])]; print(f"  {lo:>3d} to {hi:<3d} " + " ".join((f"{np.median(x):.3f} ({len(x)})" if len(x) >= FEW else f"- ({len(x)})").rjust(16) for x in row))
        A, both = partial(e, a, t); T, _ = partial(e, t, a); say = "the angle" if A >= .2 and A - T >= .1 else "the time" if T >= .2 and T - A >= .1 else "neither"
        print(f"  partial rank correlation: angle {A:+.3f}, time {T:+.3f} (angle with time {both:+.2f}) -> follows {say}")
