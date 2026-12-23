"""The recipe of docs/guide/collect.md as pictures, for the program itself: the sessions of e22_recipe.py (same motion, lens, lost pictures, part of the board covered,
smooth error of each picture), written as a recording. Simulation; the truth is written beside it.
Not as there: no 0.3 px of noise on each corner, the corners are found in noisy pictures instead. A cover hides whole tags only. Lost pictures are left out, not blurred. No rolling shutter, no uneven times.
The smooth error is .18 px, as in the research: it gives the turning error of the rig. (.5, its default until 2026-12-23, gives twice that.)
With A, L, F and a seed the error follows the pose of the board (comparison document, "errors that carry over"): each of the ten terms of the smooth error is a sum of 64 waves over the camera's rotation against the board
[deg] and its place (3 cm as 1 deg), size A px, changing over L deg; F px is left as the picture's own part. All other random numbers stay as without it. "first" writes only that many pictures.
usage: recipe_pictures.py <session> <recording folder> <truth.json> [A L F seed [first]]   then: mscal_draw_recipe <recording folder>/session.json <recording folder>/mav0/cam0/data <threads>"""
import sys, os, json
S, OUT, TRUTH = int(sys.argv[1]), sys.argv[2], sys.argv[3]; POSE = [float(x) for x in sys.argv[4:7]] + [int(sys.argv[7])] if len(sys.argv) > 7 else None; FIRST = int(sys.argv[8]) if len(sys.argv) > 8 else None
def once(s, a, b): assert s.count(a) == 1, a; return s.replace(a, b)
sys.argv = ["x", ".2", ".45", "rig3", "0", "1", "1", "120", ".18"]; s = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "e22_recipe.py")).read().split("    cam = copy.deepcopy(CAM)")[0]
s = once(s, "        if g.random() < .5: ax =", "        cover = None\n        if g.random() < .5: ax =")
s = once(s, "ok &= (v <= cut) if g.random() < .5 else (v >= 1 - cut)", "low = g.random() < .5; ok &= (v <= cut) if low else (v >= 1 - cut); cover = dict(axis=int(ax), **{'from': float(0 if low else 1 - cut), 'to': float(cut if low else 1)})")
s = once(s, "B @ g.normal(0, smooth_px / 2.2, (5, 2))", "B @ (bend := g.normal(0, smooth_px / 2.2, (5, 2)) + carried(M[q[a]], p[q[a]]))")
s = once(s, "P.append(dict(", "P.append(dict(cover=cover, bend_px=bend.tolist(), ")
def carried(R, place):
    if not POSE: return 0.0
    v = np.r_[np.degrees(Rot.from_matrix(R).as_rotvec()), place / .03]
    return np.sqrt(2 / 64) * np.cos(WAVES @ v + PHASES).sum(2) * POSE[0] / 2.2
exec(s + "    return dict(imu=np.c_[t[s], gy, ac], poses=P, n=len(q))\n")
if POSE: smooth_px = POSE[2]; h = np.random.default_rng(POSE[3]); WAVES = h.normal(0, 1 / POSE[1], (5, 2, 64, 6)); PHASES = h.uniform(0, 2 * np.pi, (5, 2, 64))
d = session(S); d["poses"] = d["poses"][:FIRST]; T0 = 1_700_000_000_000_000_000; ns = lambda t: T0 + int(round(t * 1e9))
os.makedirs(OUT + "/mav0/cam0/data"); os.makedirs(OUT + "/mav0/imu0")
P = [dict(ns=ns(p["t"]), R_ct=p["R_ct"], p_tc=p["p_tc"], bend_px=p["bend_px"], cover=p["cover"], ids=p["ids"], px=p["px"]) for p in d["poses"]]
json.dump(dict(seed=S, camera=CAM, tag_size_m=.066, tag_spacing=.30303, half_m=float(MID[0]), blur_px=.8, noise_grey=4.0, pictures=P), open(OUT + "/session.json", "w"))
with open(OUT + "/mav0/cam0/data.csv", "w") as f: f.write("#timestamp [ns],filename\n" + "".join(f"{p['ns']},{p['ns']}.png\n" for p in P))
with open(OUT + "/mav0/imu0/data.csv", "w") as f:
    f.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n" + "".join(f"{ns(r[0])}," + ",".join(f"{v:.9f}" for v in r[1:]) + "\n" for r in d["imu"]))
json.dump(dict(session=S, R_cam_imu=RCI.tolist(), t_cam_imu=TCI.tolist(), timeshift_cam_imu_s=SHIFT, pictures=len(P), of=d["n"]), open(TRUTH, "w"))
print(f"session {S}: {len(P)} of {d['n']} pictures keep the board")
