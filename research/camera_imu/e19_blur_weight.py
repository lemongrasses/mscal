"""Pictures weighed down (or left out) by the blur the gyro predicts: smear = turning speed x exposure x focal length. usage: e19_blur_weight.py <recording> <exposure ms>"""
import sys
from lab import *
import gyroatt as ga
n, ex = sys.argv[1], float(sys.argv[2]) * 1e-3; d = load(n); st = solve(n if n != "rig1_count" else "rig1")["linear"]; D0 = ga.Data(d); C0 = D0.C.copy()
m = np.array(d["imu"]); v = np.interp(D0.t + st["shift_s"], m[:, 0], np.linalg.norm(m[:, 1:4], axis=1)); smear = v * ex * D0.f; mid = (D0.t[0] + D0.t[-1]) / 2
print(f"{n}: predicted smear px, median {np.median(smear):.1f}, 90 % {np.percentile(smear, 90):.1f}; picture error: " + ", ".join(f"{a}-{b} px smear {np.median(D0.rms[(smear >= a) & (smear < b)]):.2f}" for a, b in ((0, 2), (2, 4), (4, 8), (8, 99)) if ((smear >= a) & (smear < b)).any()))
for tag, k, cut in (("as it is", 0, 1e9), ("weighed, 0.5 x smear", .5, 1e9), ("weighed, 1 x smear", 1, 1e9), ("over 4 px left out", 0, 4), ("over 8 px left out", 0, 8)):
    D0.C = C0 * (1 + (k * smear) ** 2)[:, None, None]; keep = smear < cut
    # the place's weight comes from the corners alone, so scale its covariance too
    def run(sel):
        f = ga.fit_attitude(D0, st["R_ci"], st["gyro_bias"], st["shift_s"], sel=sel & keep); p, C, _ = ga.place(D0, f); C = C * (1 + (k * smear[f["I"]]) ** 2)[:, None, None]; w = ga.lever(D0, f, p, C); w["sc"] = ga.lever(D0, f, p, C, scale="camera")["scale"]; return w
    try: w = run(D0.t > -1); q = diff(run(D0.t <= mid), run(D0.t > mid)); e = err(n, w)
    except Exception as x: print("  ", tag, "failed", x); continue
    print(f"   {tag:22s} {keep.sum():5d} pictures | err {e[0]:.3f} deg {e[1]:.1f} mm | halves {q[0]:.2f} deg {q[1]:.1f} mm | cam in IMU {cam_in_imu(w).round(2)} scale {w['sc']:.3f}", flush=True)
