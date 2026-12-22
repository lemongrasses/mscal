"""Simulation: where the constant error of "gyro attitude" comes from. Sources of error are switched off one at a time. usage: e23_bias.py <what is left on: words of noise,smooth,partial,loss,imu or none>"""
import sys; on = sys.argv[1]; sys.argv = ["x", ".2", ".45", "rig3", "0", "1", "1", "60", ".25"]
s = open("e22_recipe.py").read().split("    d = dict(camera=cam")[0]
if "noise" not in on: s = s.replace("g.normal(0, .3, px.shape)", "0")
if "smooth" not in on: s = s.replace("smooth_px / 2.2", "1e-9")
if "partial" not in on: s = s.replace("g.random() < .5: ax", "False: ax")
if "loss" not in on: s = s.replace("np.where(u < kp)", "np.where(u < 2)")
if "imu" not in on: s = s.replace(".001 * g.standard", "0 * g.standard").replace(".01 * g.standard", "0 * g.standard")
s += "    return dict(camera=cam, frame_dt=.05, frame_t=[], diagnostics={}, imu=np.c_[t[s], gy, ac].tolist(), poses=P), Mi, q, t\n"
exec(s); d, Mi, q, t = session(3)
ref = dict(R_ci=RCI, t_ci=TCI, shift_s=SHIFT, gyro_bias=np.array([.001, -.001, .001])); d2 = degrade.make(d, 0, None, 0.0); D = ga.Data(d2)
def show(tag, D, **k):
    f = ga.fit_attitude(D, RCI, ref["gyro_bias"], SHIFT, **k); p, C, _ = ga.place(D, f); w = ga.lever(D, f, p, C); sc = ga.lever(D, f, p, C, scale="camera")["scale"]; v = Rot.from_matrix(RCI @ f["R_ci"].T).as_rotvec(degrees=True)
    print(f"{on:28s} {tag:22s} rotation {np.linalg.norm(v):.3f} deg {v.round(3)} shift {(f['shift_s']-SHIFT)*1e3:+.3f} ms, bias off {(f['bias']-ref['gyro_bias'])*1e3} mrad/s, lever {np.linalg.norm(w['t_ci']-TCI)*1e3:.2f} mm, scale {sc:.4f}", flush=True)
for c in (False, True):
    for q_ in (False, True):
        ga.CONING = c; D_ = D if not q_ else copy.copy(D)
        if q_: D_.C = np.tile(np.eye(6), (len(D.t), 1, 1))
        show(("coning mended" if c else "as before") + (", equal weights" if q_ else ""), D_)
