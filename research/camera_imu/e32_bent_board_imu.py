"""Rig: camera + IMU again with the AprilGrid's shape taken into account. The shape comes from the recording of 2026-12-16 ONLY (e31, set 0 or as given), so today's
recordings are judged with something they had no part in. usage: e32_bent_board_imu.py <recording> <flat|bent> <focal length px> [edge x, twist, y mm, tag %]"""
import sys
from lab import *
import gyroatt as ga, degrade
n, how, f = sys.argv[1], sys.argv[2], float(sys.argv[3]); s = [float(v) for v in sys.argv[4:8]] if len(sys.argv) > 4 else [-6.4, .3, -3.0, -.6]
d = load(n); k = d["camera"]["intrinsics"]; q = f / k["fx"]; k["fx"] *= q; k["fy"] *= q
if how == "bent":
    a = open("e31_board_shape.py").read(); i = a.index("allX = "); j = a.index("def cal("); P = [p for p in d["poses"] if len(p["ids"]) >= 100]; exec(a[i:j])
    print(f"camera on the side z {'>' if np.median([p['p_tc'][2] for p in P]) > 0 else '<'} 0 of the board") if n == "rig3" and f > 2410 else None
    for p in d["poses"]: p["X"] = warp(p["X"], s).tolist()
d = degrade.make(d, 0, None, 0.0); nm = f"tmpb_{n}_{how}_{int(f)}"; path = save(d, nm); D = ga.Data(d); mid = float((D.t[0] + D.t[-1]) / 2)
try: L = [solve(nm, threads=1, **o).get("linear") for o in ({}, {"t_max": mid}, {"t_min": mid})]
finally: os.unlink(path)
st = L[0]; G = [ga.run(D, st, sel=x) for x in (D.t > -1, D.t <= mid, D.t > mid)]; h = diff(G[1], G[2]); hl = diff(L[1], L[2]); a = ga.lever(D, G[0]["fit"], G[0]["p"], G[0]["Cp"], scale="focal"); b = ga.lever(D, G[0]["fit"], G[0]["p"], G[0]["Cp"], scale="both")
print(f"{n} {how} f {f:.0f}: corner rms {np.median(D.rms):.3f}, turning error {np.degrees(np.median(np.linalg.norm(G[0]['fit']['res'], axis=1))):.3f} deg | gyro att.: halves {h[0]:.2f} deg {h[1]:.1f} mm, cam in IMU {cam_in_imu(G[0]).round(1)}, scale {G[0]['scale_cam']:.3f}, |g| {G[0]['gravity']:.3f}, focal {a['focal']*100:+.2f} +-{a['focal_std']*100:.2f} %, both {(b['both']*100).round(2)} | today: halves {hl[0]:.2f} deg {hl[1]:.0f} mm, cam {cam_in_imu(st).round(1)}, scale {st['scale']:.2f}, correlation {st['correlation']:.3f}, turning {min(st['excitation']):.3f}; R {Rot.from_matrix(G[0]['R_ci']).as_rotvec(degrees=True).round(2)}", flush=True)
