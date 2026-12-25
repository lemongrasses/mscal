"""Research only (docs/adr/0012, idea 6): one line of JSON for each judged thing. The rule: docs/evidence/own_lens_rule.md.
judge.py lens <recording>                      the lens from all pictures, the board as in its file ("flat") and with its shape ("shape")
judge.py place <step 2 recording> <recording of step 1>   the camera's place with that lens held: own step 2 ("held", the candidate) and with the focal length found (shown only)"""
import json, os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lens import *
from flat import size_of
def lens_of(name):
    r = ready(name); o = dict(recording=name, pictures=len(r.t)); grid = np.unique(r.X, axis=0)
    for what, b in (("flat", 0.), ("shape", 1.)): q, s, C, px, *_ = lens(r, b); o[what] = dict(f=q.cam[0], cx=q.cam[2], cy=q.cam[3], cam=q.cam.tolist(), f_std=float(np.sqrt(C[0, 0])), px=px, board=s.tolist(), size_mm=float(size_of(grid, s)))
    return o
def place_of(name, given):
    cam = np.array(lens_of(given)["shape"]["cam"]); q = ready(name); q.cam = cam.copy(); _, s, *_ = solve(poses(q, 3), (), SHAPE); r = Rec(name); r.cam = cam.copy(); r.X = bent(r.X, s); H = held(prepared(r)); kw = dict(tilt=.2, delay=1); G = H[1]["g"]; m = (G.max() - 1) // 2
    a = lever(*H, **kw); h = [lever(*H, sel=k, **kw)["place"] for k in (G <= m, G > m)]; x, *_ = found(r, H=H, **kw); return dict(recording=name, lens=given, held=a["place"].tolist(), halves=float(np.linalg.norm(h[0] - h[1])), left=a["left"], shift_ms=1e3 * H[1]["shift_s"], found=x["place"].tolist(), found_f=float(cam[0] / (1 + x["total"]["focal"])), settled=bool(x["settled"]))
if __name__ == "__main__": print(json.dumps(lens_of(sys.argv[2]) if sys.argv[1] == "lens" else place_of(*sys.argv[2:4])))
