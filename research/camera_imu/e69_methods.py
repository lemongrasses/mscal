"""Today's method and the gyro attitude one on dumps of recordings (one dump for each camera calibration), with halves and the checks' numbers; and the focal length by the accelerometer with the board as the file says, as the ruler says, and of unknown size. docs/evidence/rig_recordings_20261224.md
usage: e69_methods.py <dump>...   (refined is not run: minutes each; new_recording.py methods has it)"""
import sys
from concurrent.futures import ProcessPoolExecutor
from lab import *
import gyroatt as ga
ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002  # as the program
RULER = 494.5 / 496  # the owner's ruler, 494 x 495 mm, against the file's 496
TAPE = np.array([70, 50, -30.]); A, Z = np.array([58.7, 60.1, -19.9]), np.array([86.2, 60.1, -19.9])  # mm, IMU axes; the CAD's range is a line along the view
cad = lambda c: float(np.linalg.norm(c - A - np.clip((c - A) @ (Z - A) / ((Z - A) @ (Z - A)), 0, 1) * (Z - A)))
def ruler(d): return dict(d, poses=[dict(p, X=(np.array(p["X"]) * RULER).tolist(), p_tc=(np.array(p["p_tc"]) * RULER).tolist()) for p in d["poses"]])  # every distance smaller, the pictures as they are
def failed(c, g, s, h): return [t for t, bad in (("correlation", c < .9), ("gravity", abs(g - 9.81) > .1), ("scale", abs(s - 1) > .03), ("halves deg", h[0] > 1), ("halves ms", h[2] > 5), ("halves mm", h[1] > 20)) if bad]
def row(k, m, x, h, c, g, s): p = 10 * cam_in_imu(x); return dict(dump=k, method=m, shift_ms=1e3 * x["shift_s"], cam_mm=p.tolist(), length_mm=float(np.linalg.norm(p)), halves=h, correlation=c, gravity=g, scale=s, failed=failed(c, g, s, h), cad_mm=cad(p), tape_mm=float(np.linalg.norm(p - TAPE)), R_ci=np.array(x["R_ci"]).tolist(), t_ci=np.array(x["t_ci"]).tolist())
def one(k):
    d = load(k); T = [p["t"] for p in d["poses"]]; mid = (T[0] + T[-1]) / 2; w, a, b = (solve(k, threads=2, **s)["linear"] for s in (dict(), dict(t_max=mid), dict(t_min=mid)))
    D = ga.Data(d); G = [ga.run(D, w, sel=s) for s in (D.t > -1, D.t <= mid, D.t > mid)]; g = G[0]; F = []
    for q in (d, ruler(d)): E = D if q is d else ga.Data(q); r = g if q is d else ga.run(E, w); f = ga.lever(E, r["fit"], r["p"], r["Cp"], scale="focal"); F.append((E.f / (1 + float(f["focal"])), E.f * float(f["focal_std"]), (10 * cam_in_imu(f)).tolist(), (1e3 * f["std"]).tolist()))
    f = ga.lever(D, g["fit"], g["p"], g["Cp"], scale="both"); F.append((D.f / (1 + float(f["both"][0])), D.f * float(f["both_std"][0]), (10 * cam_in_imu(f)).tolist(), (1e3 * f["std"]).tolist())); size = (100 * float(f["both"][1]), 100 * float(f["both_std"][1]))
    return [row(k, "today", w, diff(a, b), w["correlation"], w["gravity"], w["scale"]), row(k, "gyro attitude", g, diff(G[1], G[2]), w["correlation"], g["gravity"], g["scale_cam"])], dict(dump=k, used=D.f, file=F[0], ruler=F[1], both=F[2], size=size, sigma_px=float(g["fit"]["sigma"]), pictures=len(T))
def say(r): return f"{r['dump']:9s} {r['method']:13s} shift {r['shift_ms']:+7.2f} ms | camera from the IMU {np.round(r['cam_mm']).astype(int).tolist()} mm, {r['length_mm']:.0f} long, {r['cad_mm']:.0f} from the CAD, {r['tape_mm']:.0f} from the tape | halves {r['halves'][0]:.2f} deg {r['halves'][1]:.0f} mm {r['halves'][2]:.1f} ms | correlation {r['correlation']:.3f} gravity {r['gravity']:.3f} scale {r['scale']:.3f} | failed: {', '.join(r['failed']) or 'none'}"
if __name__ == "__main__":
    with ProcessPoolExecutor(3) as ex: R = list(ex.map(one, sys.argv[1:]))
    for rows, _ in R: [print(say(r)) for r in rows]
    print("\nfocal length by the accelerometer (mean of fx and fy, px; the spread is stated, not proven)")
    for _, f in R: print(f"{f['dump']:9s} in use {f['used']:.0f} | board as in the file {f['file'][0]:.0f} +- {f['file'][1]:.0f} | by the ruler {f['ruler'][0]:.0f} +- {f['ruler'][1]:.0f} | size unknown too {f['both'][0]:.0f} +- {f['both'][1]:.0f} (size {f['size'][0]:+.2f} +- {f['size'][1]:.2f} %) | {f['pictures']} pictures, corners {f['sigma_px']:.2f} px\n" + " " * 12 + "place with that focal length (mm, IMU axes): " + "; ".join(f"{k} {np.round(f[k][2]).astype(int).tolist()}" for k in ("file", "ruler", "both")))
    os.makedirs(W + "/build/new_recordings", exist_ok=True); json.dump(dict(methods=[r for q, _ in R for r in q], focal=[f for _, f in R]), open(W + "/build/new_recordings/methods_" + sys.argv[1] + ".json", "w"))
