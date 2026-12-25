"""KI-58, second trial, recordings: the repaired program against today's. usage: public2.py judged | public2.py <out name> <recording>... (shown only). Halves are shown."""
import sys, json, subprocess, os, tempfile; sys.path.insert(0, "research/camera_imu")
from lab import *
O = f"{W}/build/steps/ki58"
def go(a):
    n, t, o = a; f = tempfile.NamedTemporaryFile("w", suffix=".json", dir="/dev/shm", delete=False); json.dump(dict(refine=True, threads=2, **o), f); f.close()
    try: r = subprocess.run([f"{O}/tool_{t}", "solve", f"{B}/dump/{n}.json", f.name], capture_output=True, text=True); return json.loads(r.stdout)
    finally: os.unlink(f.name)
FIVE = ["euroc_ref", "tum_ref", "tum2_ref", "tum3_ref", "tum4_ref"]; judged = sys.argv[1] == "judged"
F, N = f"{O}/fixed_{sys.argv[1]}.json", FIVE if judged else sys.argv[2:]; H = {}
if judged: assert not os.path.exists(F) and len(sys.argv) == 2 and all(reference(n) for n in FIVE), "judged: a new file and all five references"
else: assert not set(N) & set(FIVE)
for n in N: a, b = span(load(n)); H[n] = ({}, dict(t_max=(a + b) / 2), dict(t_min=(a + b) / 2))
D = json.load(open(F)) if os.path.exists(F) else {}; J = [(n, t, i) for n in N for t in ("today", "fixed") for i in range(3) if f"{n} {t} {i}" not in D]
with ThreadPoolExecutor(3) as ex:
    for j, r in zip(J, ex.map(lambda j: go((j[0], j[1], H[j[0]][j[2]])), J)): D["%s %s %d" % j] = r; json.dump(D, open(F, "w"))
ran = lambda q: q["message"].startswith("noise estimated in 4 of 4 passes ("); met = []
for n in N:
    E = {}
    for t in ("today", "fixed"):
        q, a, b = (D[f"{n} {t} {i}"]["refined"] for i in range(3)); h = diff(a, b); E[t] = (*err(n, q), abs(1e3 * q["shift_s"])) if judged else None; no = "" if t == "today" or ran(q) else "NOT ESTIMATED IN EVERY PASS: " + q["message"]
        print(f"{n:9s} {t:5s} " + (no or (f"off by {E[t][0]:.4f} deg {E[t][1]:.2f} mm {E[t][2]:.3f} ms" if judged else "no reference") + f" | noise gyro {q['gyro_factor']:.2e} accelerometer {q['accel_factor']:.2e} | camera from the IMU {(10 * cam_in_imu(q)).round(1).tolist()} mm shift {1e3 * q['shift_s']:+.2f} ms | {q['seconds']:.0f} s | halves " + (f"{h[0]:.2f} deg {h[1]:.1f} mm {h[2]:.2f} ms" if t == "today" or (ran(a) and ran(b)) else "NOT ESTIMATED IN EVERY PASS: " + " / ".join(x["message"] for x in (a, b) if not ran(x)))), flush=True)
    ok = ran(D[f"{n} fixed 0"]["refined"]); print("          passes:", D[f"{n} fixed 0"]["refined"]["message"])
    if not ok: print("          NOT ESTIMATED IN EVERY PASS: no comparison"); met.append(False); continue
    if judged:
        w = [E["fixed"][i] - E["today"][i] for i in range(3)]; met.append(bool(w[0] <= .01 and w[1] <= .5 and w[2] <= .05)); print(f"          worse by {w[0]:+.4f} deg (0.01) {w[1]:+.2f} mm (0.5) {w[2]:+.3f} ms (0.05): {met[-1]}")
    else: m = diff(D[f"{n} today 0"]["refined"], D[f"{n} fixed 0"]["refined"]); print(f"          no reference; moves by {m[0]:.3f} deg {m[1]:.1f} mm {m[2]:.2f} ms")
if judged: assert len(met) == 5; print("CONDITIONS 1 (recordings) and 4:", all(met), met)
