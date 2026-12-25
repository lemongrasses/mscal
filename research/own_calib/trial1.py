"""Research only (docs/adr/0012, idea 1 with the switches of idea 4): twins of real recordings with everything wrong that may be wrong, a focal length given 1 % too short, right and 1 % too long, and the camera's place by each way.
usage: trial1.py sim <first seed> <seeds> <twin>...   one line of JSON for every session
       trial1.py table <file>...                      what they come to
       trial1.py real <recording>...                  the same on real recordings
       trial1.py show <file>...                       what they come to"""
import json, os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from chain import *
PARTS = {"none": {}, "tilt": dict(tilt=.2), "tilt+delay": dict(tilt=.2, delay=1), "tilt+delay+scale": dict(tilt=.2, delay=1, g0=1)}; ALL = "tilt+delay+scale"
STEP1, OWN = .009, .0035  # how far step 1 scatters on the rig, and what the accelerometer's focal length is trusted to beside its stated error (shares)
GOOD, BAD, SURE = .0015, .015, .5  # for "either": step 1 was good (this scatter) or it was not (that one), and how likely it was good
GIVEN = (-.01, 0., .01); WAYS = ("held", "found", "pulled", "corrected", "either", "honest")
LENS_OFF = dict(rig=dict(cx=10., cy=10., k1=.015), public=dict(cx=.5, cy=.5, k1=.0005))  # about how far step 1's middle (px) and first distortion value are off

def ways(e, s, lens=0.):  # e: share by which the given focal length is too long, as found; s: its stated error; lens: how far it moves when step 1's middle and distortion are off -> what part of e is believed, by way
    v = s**2 + OWN**2; n = lambda t: np.exp(-e**2 / 2 / (t**2 + v)) / np.sqrt(t**2 + v); a = SURE * n(GOOD); b = (1 - SURE) * n(BAD)
    h = v + lens**2
    return dict(honest=STEP1**2 / (STEP1**2 + h), held=0., found=1., pulled=STEP1**2 / (STEP1**2 + v), corrected=float(abs(e) > 2 * np.sqrt(v)), either=float((a * GOOD**2 / (GOOD**2 + v) + b * BAD**2 / (BAD**2 + v)) / (a + b)))

def half(f, k):  # which pictures belong to the first (0) or second (1) half of the stretches
    G = f["g"]; m = (G.max() - 1) // 2; return G <= m if k == 0 else G > m

def lens_share(r, x, H, off):  # how far the found focal length moves (share), with the camera's middle and first distortion value off by `off`: one more round for each, from the solution
    m = []
    for n, d in off.items(): y, _, _ = found(changed(r, {"focal": x["base"]["focal"], n: d}), H=None, most=2, **dict(PARTS[ALL], g0=x["g0"])); m.append((1 + x["base"]["focal"]) * (1 + y["total"]["focal"]) / (1 + x["total"]["focal"]) - 1)
    return m

def solve_all(r, g0, given=GIVEN, off=None):
    """r: corners with the right focal length in the camera (in a real recording: the published one). Found once, from there: what a given focal length off by e would find is the same focal length, off by e more (shown on real recordings: given 0 and -1 % find the same).
    -> for every set of parts: the place with every given focal length held, the place found, the focal length found, its stated error, the other unknowns, both halves"""
    kw = lambda k: dict(PARTS[k], g0=g0) if "g0" in PARTS[k] else PARTS[k]; H0 = held(r); x, H, O = found(r, H=H0, **kw(ALL)); HE = {e: H0 if not e else held(changed(r, dict(focal=1 / (1 + e) - 1)), H0[1]) for e in given}; o = {}
    for k in PARTS:
        y = x if k == ALL else lever(*H, lens=O, **kw(k)); total = lambda q: (1 + x["base"]["focal"]) * (1 + q["focal"]) - 1; ha = [lever(*H, lens=O, sel=half(H[1], j), **kw(k)) for j in (0, 1)]
        o[k] = dict(held=[lever(*HE[e], **kw(k))["place"].tolist() for e in given], found=y["place"].tolist(), focal=total(y), focal_std=y["sd"]["focal"], left=y["left"], halves=[total(q) for q in ha], halves_place=[q["place"].tolist() for q in ha], **{u: y[u] for u in ("scale", "delay") if u in y})
    x["g0"] = g0; m = lens_share(r, x, H, off) if off else [0.]
    return dict(parts=o, lens_moves=[float(v) for v in m], lens=float(np.linalg.norm(m)), view=H0[1]["R_ci"][2].tolist(), distance=float(np.median(np.linalg.norm(H0[2], axis=1))), rounds=x["rounds"], settled=bool(x["settled"]), R_ci=H[1]["R_ci"].tolist())

def places(q, given=GIVEN):  # a result of solve_all -> place (mm) by parts, way and given focal length
    o = {}
    for k, x in q["parts"].items():
        for j, e in enumerate(given):
            t = (1 + e) * (1 + x["focal"]) - 1
            for w, b in ways(t, x["focal_std"], q.get("lens", 0.)).items(): o[k, w, e] = np.array(x["held"][j]) + b * (np.array(x["found"]) - np.array(x["held"][j]))
    return o

off_of = lambda n: LENS_OFF["public" if n.startswith(("tum", "euroc")) else "rig"]
def faults(name, g):  # what is wrong in one session: drawn once, the same for the three focal lengths
    if name.startswith(("tum", "euroc")): return dict(middle=g.normal(0, .5, 2), k1=g.normal(0, .0005), scale=g.normal(0, .003), delay=g.normal(.0008, .0008), bend=g.normal(0, 1), smooth=.25, together=5., corners=.12, inward=(g.normal(0, .05), .05), axes=(.001, .001))
    return dict(middle=g.normal(0, 10, 2), k1=g.normal(0, .015), scale=g.normal(0, .003), delay=g.normal(.0027, .0005), bend=g.normal(0, 2), smooth=.35, together=5., corners=.15, inward=(g.normal(.6, .15), .2), axes=(.002, .002))

def sim(first, seeds, names):
    from twin import Twin
    for n in names:
        tw = Twin(n); c = tw.self_check(); assert c["rate_worst"] < 1e-4 and not c["rate_slow_zero"] and c["accel_worst"] < .01, c; l = tw.like(); assert l[0] < 15 and l[1] < 1, l; true = (-1e3 * tw.R_ci.T @ tw.t_ci).tolist()
        for s in range(first, first + seeds):
            F = faults(n, np.random.default_rng([s, 1])); r = tw.make(s, **F); today = [lever(*held(prepared(changed(r, dict(focal=1 / (1 + e) - 1)) if e else copy.copy(r), number=False)))["place"].tolist() for e in GIVEN]
            print(json.dumps(dict(twin=n, seed=s, true=true, today=today, faults={k: np.array(v).tolist() for k, v in F.items()}, **solve_all(prepared(r), gravity_of(n), off=off_of(n)))), flush=True)

REF = dict(tum=[45.4, -72.7, -45.1], euroc=[-21.6, -64.7, 9.8])  # published places of the left cameras, mm

def real(names):  # recordings with a published answer, and the rig's (none: only how well they agree)
    for n in names:
        today = [lever(*held(prepared(changed(Rec(n), dict(focal=1 / (1 + e) - 1)) if e else Rec(n), number=False)))["place"].tolist() for e in GIVEN]; r = prepared(Rec(n)); q = solve_all(r, gravity_of(n), off=off_of(n)); true = next((v for k, v in REF.items() if n.startswith(k)), None)
        print(json.dumps(dict(name=n, true=true, given_px=float(r.cam[:2].mean()), inward=r.inward, today=today, **q)), flush=True)

def show(files):
    for q in (json.loads(l) for f in files for l in open(f) if l.startswith("{")):
        T = q["true"]; off = lambda p: "[" + " ".join(f"{v:6.1f}" for v in p) + "]" + (f" off {np.linalg.norm(np.subtract(p, T)):4.1f}" if T else ""); L = places(q); print(f"\n{q['name']}: focal length given {q['given_px']:.1f} px, inward {q['inward'][0]:.2f} px" + (f", published place {T}" if T else "") + ("" if q["settled"] else "   NOT SETTLED")); print("  as today, given right      ", off(q["today"][1]))
        for k, x in q["parts"].items(): print(f"  {k:17s} held     ", off(x["held"][1]), f"  found {off(x['found'])}  f {q['given_px'] / (1 + x['focal']):.1f} +- {q['given_px'] * x['focal_std']:.1f} px, halves {q['given_px'] / (1 + x['halves'][0]):.1f} {q['given_px'] / (1 + x['halves'][1]):.1f}, {np.linalg.norm(np.subtract(*x['halves_place'])):.1f} mm apart; left {x['left']:.2f}" + (f", delay {1e3 * x['delay']:.2f} ms" if "delay" in x else "") + (f", scale {100 * x['scale']:+.2f} %" if "scale" in x else ""))
        if T: print("  given -1 %, 0, +1 %, off by: as today " + " ".join(f"{np.linalg.norm(np.subtract(p, T)):4.1f}" for p in q["today"]) + "; all parts " + "; ".join(w + " " + " ".join(f"{np.linalg.norm(L[ALL, w, e] - T):4.1f}" for e in GIVEN) for w in WAYS))

def table(files):
    Q = [json.loads(l) for f in files for l in open(f) if l.startswith("{")]; rms = lambda v: float(np.sqrt(np.mean(np.square(v)))) if len(v) else np.nan
    for world, ok in (("the rig's twins", lambda n: not n.startswith(("tum", "euroc"))), ("public twins", lambda n: n.startswith(("tum", "euroc")))):
        S = [q for q in Q if ok(q["twin"])]
        if not S: continue
        print(f"\n{world}: {len(S)} sessions. The camera's place off by (RMS, mm; in brackets along the view), with the focal length given 1 % too short, right, 1 % too long"); L = [places(q) for q in S]
        def line(name, get):
            D = {e: [np.array(get(i, e)) - S[i]["true"] for i in range(len(S))] for e in GIVEN}; print(f"  {name:29s}" + "".join(f"  {rms(np.linalg.norm(D[e], axis=1)):5.1f} ({rms([d @ np.array(q['view']) for d, q in zip(D[e], S)]):4.1f})" for e in GIVEN) + f"   all {rms([np.linalg.norm(d) for x in D.values() for d in x]):5.1f}, worst {max(np.linalg.norm(d) for x in D.values() for d in x):5.1f}")
        line("as today (corners as they are)", lambda i, e: S[i]["today"][GIVEN.index(e)])
        for k in PARTS:
            for w in WAYS: line(f"{k:17s} {w}", lambda i, e: L[i][k, w, e])
            E = [q["parts"][k] for q in S]; h = [abs(x["halves"][0] - x["halves"][1]) for x in E]; hp = [np.linalg.norm(np.subtract(*x["halves_place"])) for x in E]
            print(f"  {k:17s} focal length found off by {100 * rms([x['focal'] for x in E]):.2f} % (RMS; middle {100 * np.median([x['focal'] for x in E]):+.2f}), stated {100 * np.median([x['focal_std'] for x in E]):.2f}; halves apart {100 * np.median(h):.2f} %, {np.median(hp):.1f} mm (middle); left over {np.median([x['left'] for x in E]):.2f}" + (f"; delay off by {1e3 * rms([x['delay'] - q['faults']['delay'] for x, q in zip(E, S)]):.2f} ms" if "delay" in E[0] else "") + (f"; scale off by {100 * rms([x['scale'] - q['faults']['scale'] for x, q in zip(E, S)]):.2f} %" if "scale" in E[0] else ""))
        print(f"  not settled: {sum(not q['settled'] for q in S)}")
if __name__ == "__main__":
    if sys.argv[1] == "sim": sim(int(sys.argv[2]), int(sys.argv[3]), sys.argv[4:])
    if sys.argv[1] == "table": table(sys.argv[2:])
    if sys.argv[1] == "real": real(sys.argv[2:])
    if sys.argv[1] == "show": show(sys.argv[2:])
