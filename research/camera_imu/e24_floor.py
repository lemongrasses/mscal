"""The least error allowed for the integrated gyro in "gyro attitude": simulation (truth known, 3 sessions, turning error as on the rig) and the public data. usage: e24_floor.py sim <seed> | <recording>"""
import sys; what = sys.argv[1]; G = [(0, 0), (.02, .002), (.05, .005), (.1, .005), (.1, .01), (.2, .02)]
import numpy as np
if what == "sim":
    seed = int(sys.argv[2]); sys.argv = ["x", ".2", ".45", "rig3", "0", "1", "1", "120", ".18"]
    exec(open("e22_recipe.py").read().split("    d = dict(camera=cam")[0] + "    return dict(camera=cam, frame_dt=.05, frame_t=[], diagnostics={}, imu=np.c_[t[s], gy, ac].tolist(), poses=P)\n"); d = degrade.make(session(seed), 0, None, 0.0)
    D = ga.Data(d); st = dict(R_ci=RCI, gyro_bias=np.zeros(3), shift_s=SHIFT + .003); ref = dict(R_ci=RCI, t_ci=TCI, shift_s=SHIFT); e = lambda w: diff(w, ref)[:2]
else:
    from lab import *
    import gyroatt as ga
    D = ga.Data(load(what)); st = solve(what)["linear"]; e = lambda w: err(what, w)
mid = (D.t[0] + D.t[-1]) / 2
for con in (False, True):
    for r, l in G if con else G[:1]:
        ga.CONING, ga.ROT_FLOOR, ga.LEVER_FLOOR = con, r, l; w, a, b = (ga.run(D, st, sel=x) for x in (D.t > -1, D.t <= mid, D.t > mid)); q = e(w); h = diff(a, b)
        print(f"{' '.join(sys.argv[1:2]) if what != 'sim' else 'sim ' + str(seed):10s} coning {'mended' if con else 'no':6s} floors {r} deg {l*1000:.0f} mm/s: {q[0]:.3f} deg {q[1]:.1f} mm | halves {h[0]:.2f} deg {h[1]:.1f} mm | shift {w['shift_s']*1e3:+.3f} ms, scale {w['scale_cam']:.3f}, stated {np.degrees(np.linalg.norm(w['fit']['std'][:3])):.3f} deg {np.linalg.norm(w['std'])*1e3:.1f} mm", flush=True)
