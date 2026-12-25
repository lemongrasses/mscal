"""Is the checkerboard's own shape the reason for its focal length? The same views with a flat and with a bent board. Rule: docs/evidence/rig_recordings_20261224.md. usage: e80_checker_shape.py <checkerboard dump> <the program's run.json>"""
import sys
from concurrent.futures import ThreadPoolExecutor
from joint import *
import cv2
import e53_focal as e53
from e70_prefer import pictures
if __name__ == "__main__":
    name, r = sys.argv[1], json.load(open(sys.argv[2])); d = load(name); P, _ = pictures(name); T = [round(p["t"], 6) for p in d["poses"]]; at = {t: i for i, t in enumerate(T)}
    P = [dict(p, i=at[round(p["t"], 6)], tv=p["tv"] + cv2.Rodrigues(p["rv"])[0] @ ((p["X"].max(0) + p["X"].min(0)) / 2 - [e53.CEN, e53.CEN, 0]).reshape(3, 1)) for p in P]
    move = e53.movement(P); S = [p for p, m in zip(P, move) if m <= 2]; z = np.array([e53.posture(p)[1] for p in S]); far = np.median(z); t0, end = T[0], T[-1] - T[0] + 1e-6; use = lambda Q, n=36: [p["i"] for p in ([Q[k] for k in e53.spread(Q, n)] if len(Q) > n else Q)]
    G = {f"half {k + 1}": use([p for p in S if k * end / 2 <= p["t"] - t0 < (k + 1) * end / 2]) for k in range(2)} | {f"third {k + 1}": use([p for p in S if k * end / 3 <= p["t"] - t0 < (k + 1) * end / 3]) for k in range(3)} | {"near": use([p for p, q in zip(S, z) if q <= far]), "far": use([p for p, q in zip(S, z) if q > far]), "all still, 70": use(S, 70), "all still, 140": use(S, 140)}
    by = {p["f"]: p for p in P}; f = [by[k] for k in r["selection"]["calibration_frames"] if k in by]; G |= {"the program's 36": [p["i"] for p in f], "the program's, half 1": [p["i"] for p in f if p["t"] - t0 < end / 2], "the program's, half 2": [p["i"] for p in f if p["t"] - t0 >= end / 2]}
    C = cam(d); J = [(g, b, dict(recordings=[], views=[dict(dump=path(name), group="a", board="b", tags=False, pick=k)], groups={"a": dict(camera=C)}, boards={"b": dict(hold=["inward"] + ([] if b else ["bend"]))}, extrinsic=dict(R_ci=np.eye(3).tolist(), t_ci=[0, 0, 0]), outer=4, iterations=100)) for g, k in G.items() for b in (0, 1)]
    with ThreadPoolExecutor(5) as ex: R = {j[:2]: r for j, r in zip(J, ex.map(lambda j: run(j[2], threads=1), J))}
    print(f"{'':24s} views | flat: fx, fy, middle, error | bent: fx (own error), fy, middle, error, heights at the two sides (mm)")
    for g, k in G.items():
        a, b = R[g, 0], R[g, 1]; x, y = a["cameras"]["a"], b["cameras"]["a"]; c, e = x["camera"], y["camera"]; h = b["boards"]["b"]; print(f"{g:24s} {len(k):3d}   | {c[0]:.1f} {c[1]:.1f}  {c[2]:.0f} {c[3]:.0f}  {x['views_rms_px']:.3f} | {e[0]:.1f} ({b['std']['camera a'][0]:.1f}) {e[1]:.1f}  {e[2]:.0f} {e[3]:.0f}  {y['views_rms_px']:.3f}  {1e3 * h[1]:+.2f} {1e3 * h[2]:+.2f}")
    parts = [g for g in G if g[:4] in ("half", "thir", "near", "far")]; F = lambda b: np.array([R[g, b]["cameras"]["a"]["camera"][0] for g in parts]); H = np.array([R[g, 1]["boards"]["b"][1:] for g in parts]) * 1e3; m = np.median(H, 0); a = R["all still, 140", 1]["cameras"]["a"]["camera"]
    print(f"1. parts apart by {np.ptp(F(0)):.1f} px flat, {np.ptp(F(1)):.1f} px bent (at most half asked): {np.ptp(F(1)) <= np.ptp(F(0)) / 2}\n2. heights: middle {m.round(2).tolist()} mm, farthest from it {abs(H - m).max(0).round(2).tolist()} (1.5 asked, middle at least 1): {bool(abs(H - m).max() <= 1.5 and abs(m).max() >= 1)}\n3. all together {np.mean(a[:2]):.1f} (2373 to 2393 asked): {2373 <= np.mean(a[:2]) <= 2393}")
