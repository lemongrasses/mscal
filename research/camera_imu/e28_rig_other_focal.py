"""Rig: which results depend on the focal length in use? All of it again with one that is 1.2 % shorter; poses solved again. usage: e28_rig_other_focal.py"""
from lab import *
import gyroatt as ga, degrade
from concurrent.futures import ProcessPoolExecutor
def job(a):
    n, k = a; d = load(n)
    for c in ("fx", "fy"): d["camera"]["intrinsics"][c] *= k
    d = degrade.make(d, 0, None, 0.0); nm = f"tmpf_{n}_{k}"; p = save(d, nm)
    try: st = solve(nm)["linear"]
    finally: os.unlink(p)
    D = ga.Data(d); mid = (D.t[0] + D.t[-1]) / 2; w, a_, b = (ga.run(D, st, sel=x) for x in (D.t > -1, D.t <= mid, D.t > mid)); h = diff(a_, b); f = ga.lever(D, w["fit"], w["p"], w["Cp"], scale="focal")
    return n, k, {q: np.array(w[q]) for q in ("R_ci", "t_ci")} | {"shift_s": w["shift_s"]}, f"halves {h[0]:.2f} deg {h[1]:.1f} mm, scale {w['scale_cam']:.3f}, |g| {w['gravity']:.3f}, cam in IMU {cam_in_imu(w).round(1)}, shift {w['shift_s']*1e3:.2f} ms, corner rms {np.median(D.rms):.3f}, focal {f['focal']*100:+.2f} % | today: scale {st['scale']:.2f}, correlation {st['correlation']:.3f}, turning {min(st['excitation']):.3f}"
if __name__ == "__main__":
    with ProcessPoolExecutor(4) as ex: R = list(ex.map(job, [(n, k) for n in ("rig1_count", "rig3") for k in (1.0, 1 / 1.012)]))
    for n, k, w, t in R: print(f"{n} focal x {k:.4f}: {t}")
    for i in (0, 1): q = diff(R[i][2], R[i + 2][2]); print(f"rig 1 against rig 3, focal x {R[i][1]:.4f}: {q[0]:.2f} deg {q[1]:.1f} mm")
    for i in (0, 2): q = diff(R[i][2], R[i + 1][2]); print(f"{R[i][0]}, one focal length against the other: {q[0]:.3f} deg {q[1]:.1f} mm")
