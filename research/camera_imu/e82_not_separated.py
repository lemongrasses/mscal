"""The same pictures with the board's small squares searched as separated and as not separated: more of the board, fewer wrong poses, better correlation? Rule: docs/evidence/rig_recordings_20261224.md. usage: e82_not_separated.py <separated>=<not separated> ..."""
import sys
from concurrent.futures import ProcessPoolExecutor
from lab import *
import gyroatt as ga
from e77_outwards import amount
def one(n):
    ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002; d = load(n); l = solve(n, threads=2)["linear"]; D = ga.Data(d); g = ga.fit_attitude(D, l["R_ci"], l["gyro_bias"], l["shift_s"]); c = np.array([len(p["ids"]) for p in d["poses"]]); k = np.array([len(p["ids"]) for p in d["poses"] if len(p["ids"]) >= 12])[g["I"]]
    e = np.degrees(np.linalg.norm(g["res"], axis=1)); return dict(n=n, pictures=len(d["frame_t"]), poses=len(c), many=int((c >= 96).sum()), whole=int((c == 144).sum()), wrong=int((e > 1).sum()), judged=len(e), few=float(np.mean(e[k < 48] > 1)), nfew=int((k < 48).sum()), inwards=amount(d), correlation=l["correlation"], gravity=l["gravity"], scale=l["scale"], turning=min(l["excitation"]))
if __name__ == "__main__":
    A = [a.split("=") for a in sys.argv[1:]]
    with ProcessPoolExecutor(3) as ex: R = {r["n"]: r for r in ex.map(one, sum(A, []))}
    ok = []
    for a, b in A:
        for t, n in (("separated", a), ("not separated", b)): r = R[n]; print(f"{n:8s} {t:14s} poses {r['poses']} of {r['pictures']} | 96 corners and more {r['many']}, whole board {r['whole']} | off by over 1 deg {r['wrong']} of {r['judged']} ({r['wrong'] / r['judged']:.1%}); under 48 corners {r['nfew']} ({r['few']:.0%} of them off) | inwards {r['inwards']:.2f} px | today's method: correlation {r['correlation']:.3f} gravity {r['gravity']:.3f} scale {r['scale']:.3f} turning {r['turning']:.2f}")
        x, y = R[a], R[b]; t = (y["many"] > x["many"], y["wrong"] < x["wrong"], y["correlation"] > x["correlation"]); ok += t; print("   more with 96 corners:", t[0], "| fewer wrong poses:", t[1], "(share:", str(y["wrong"] / y["judged"] < x["wrong"] / x["judged"]) + ")", "| higher correlation:", t[2])
    print("better by the rule:", all(ok), f"({sum(ok)} of {len(ok)})")
