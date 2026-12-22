"""Simulation: six_sides.py on recordings written as the page writes them, with a known scale and turning by hand between the sides."""
import os, shutil, subprocess, sys
import numpy as np
B = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../build/research/out/six"); K = np.array([.988, 1.004, .997]); b = np.array([.02, -.01, .03]); L = dict(ok=0)
def make(name, sides, drift=.003, secs=15, seed=0, lean=8):
    g = np.random.default_rng(seed); U = []
    for ax, s in sides: u = np.zeros(3); u[ax] = s; q = g.normal(size=3); q[ax] = 0; q /= np.linalg.norm(q); l = np.radians(g.uniform(0, lean)); U.append(u * np.cos(l) + q * np.sin(l))
    a, w = [], []
    for j, u in enumerate(U):
        n = secs * 100; a.append(np.tile(u * 9.789 * K + b + g.normal(0, drift, 3), (n, 1)) + g.normal(0, .0035, (n, 3))); w.append(np.tile([.001, -.001, .001], (n, 1)) + g.normal(0, .0005, (n, 3)))
        if j + 1 < len(U): f = np.linspace(0, 1, 500)[:, None]; v = u * (1 - f) + U[j + 1] * f + 1e-3; v /= np.linalg.norm(v, axis=1)[:, None]; a.append(v * 9.789 + g.normal(0, .8, v.shape)); w.append(g.normal(0, .3, v.shape) + .3)
    a, w = np.vstack(a), np.vstack(w); t = 1797929496232861114 + (np.arange(len(a)) * 10_000_000 + np.abs(g.normal(0, 3e6, len(a)))).astype(np.int64); keep = g.random(len(a)) > .002
    d = f"{B}/{name}/20261223_000000_camera_imu/mav0/imu0"; os.makedirs(d, exist_ok=True)
    with open(d + "/data.csv", "w") as f: f.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n" + "".join(f"{q}," + ",".join("%.17g" % v for v in (*x, *y)) + "\n" for q, x, y, z in zip(t, w, a, keep) if z))
    r = subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "six_sides.py"), f"{B}/{name}"], capture_output=True, text=True); return r.returncode, r.stdout + r.stderr
six = [(2, -1), (2, 1), (1, 1), (1, -1), (0, 1), (0, -1)]; full = six + six[:1]
c, s = make("good", full); print(s, "exit", c)
E_ = []
for i in range(1, 21):
    c, s = make("many", full, seed=i); L["ok"] += c == 0; v = [l for l in s.splitlines() if l.startswith("  x: scale")]; E_.append(float(v[0].split()[2]) - -1.2 if v else np.nan)
print(f"20 good recordings: {L['ok']} usable; x scale off by {np.nanstd(E_):.3f} % typically, {np.nanmax(np.abs(E_)):.3f} at most")
for n, k in (("one side missing", dict(sides=six[:5] + six[:1])), ("nothing repeated", dict(sides=six)), ("only 4 s each", dict(sides=full, secs=4)), ("drift of 60 mm/s2", dict(sides=full, drift=.06))): c, s = make("bad", **k); print(f"{n}: exit {c}: {s.strip().splitlines()[-1]}")
shutil.rmtree(B)
