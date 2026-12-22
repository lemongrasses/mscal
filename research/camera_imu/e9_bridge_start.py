"""Bridging alone, segment length, and a bad start. usage: e9_bridge_start.py <recording> [losses noise]"""
import sys
from lab import *
import gyroatt as ga, degrade
n = sys.argv[1]; d = load(n); st = solve(n)["linear"]
if len(sys.argv) > 2: d = degrade.make(d, 1, sys.argv[2], 0.5, float(sys.argv[3]))
D = ga.Data(d); base = ga.run(D, st); rng = np.random.default_rng(0)
def line(tag, w):
    e, q, s = err(n, w), diff(base, w), w["fit"]["std"]
    print(f"{' '.join(sys.argv[1:]):18s} {tag:26s} from the reference {e[0]:.3f} deg {e[1]:5.1f} mm | from the base {q[0]:.3f} deg {q[1]:5.1f} mm {q[2]:.2f} ms | stated {np.degrees(np.linalg.norm(s[:3])):.3f} deg {np.linalg.norm(w['std'])*1e3:.1f} mm", flush=True)
line("base (10 s)", base)
try: line("lost pictures not bridged", ga.run(D, st, bridge=False, same_seg=False))
except Exception as e: print("not bridged: failed", e)
for s in (3, 30): line(f"stretches of {s} s", ga.run(D, st, seg=s))
for k in range(2):
    v = rng.normal(size=3); v /= np.linalg.norm(v); b = dict(st); b["R_ci"] = (np.array(st["R_ci"]) @ Rot.from_rotvec(np.radians(5) * v).as_matrix()).tolist(); b["shift_s"] = st["shift_s"] + (.015 if k else -.015); b["gyro_bias"] = [0, 0, 0]
    line("start 5 deg, 15 ms off", ga.run(D, b))
