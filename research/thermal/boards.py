"""Research only: made-up pictures of a calibration board as a small thermal camera sees it (160 x 120, 16 bit), written as a recording for mscal's own step 1, whose answer is then compared with the known lens.
usage: boards.py <mscal> <new scratch folder> <board> <square or tag, px> <pictures> <seed> [name=value ...]     board: c7x5 (inner corners across x down) or a4x3 (tags across x down)
values: contrast noise pattern (hundredths of a kelvin), blur (px), soft (edge of the heat on the board, share of a square), tilt (deg, largest), sep (AprilGrid: separate_corners), squares (AprilGrid: 0 leaves out the black corner squares), up (detect on a picture enlarged this often), f k1, stretch (0: divide by 256, as today; 1: each picture by itself; 2: exactly as the converter), scene (from the coldest to the hottest place around the board), far (every second picture with the board at this share of the size, pushed into a corner of the picture), judge (1: with held-out pictures and mscal's own acceptance), area (with judge: the area of use, px from the middle)"""
import sys, os, json, re, subprocess, numpy as np, cv2; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from turning import rays, pixels, Ro, C0, gaussian_filter
SS = 5  # rays per pixel and direction
def texture(b, res=40):  # white 1, black 0; res: texels per square or tag cell group; -> picture, origin of the board's first corner in it, texels per unit (square or tag)
    a, d = (int(x) for x in b[1:].split("x"))
    if b[0] == "c": g = (np.add.outer(np.arange(d + 1), np.arange(a + 1)) % 2).astype(np.float32); T = np.kron(g, np.ones((res, res), np.float32)); m = res; T = np.pad(T, m, constant_values=1); return T, np.array([m + res, m + res]), res, (a, d)
    res = 80; gap = int(.3 * res); p = res + gap; T = np.ones((d * p + gap, a * p + gap), np.float32); D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    for r in range(d):
        for c in range(a): T[gap + r * p:gap + r * p + res, gap + c * p:gap + c * p + res] = np.rot90(cv2.aruco.drawMarker(D, (d - 1 - r) * a + c, res), TURN) / 255.
    for r in range(d + 1 if SQUARES else 0):
        for c in range(a + 1): T[r * p:r * p + gap, c * p:c * p + gap] = 0
    return np.pad(T, gap, constant_values=1), np.array([2 * gap, 2 * gap]), res, (a, d)
TURN = 2; SEP = {}; SQUARES = True
def make(b, s, n, seed, f=165., k1=-.26, contrast=300., noise=8., pattern=5., blur=.7, soft=.05, tilt=40., middle=(3., -2.), far=0., scene=0., **_):
    """-> 16-bit pictures and the true corners (checkerboard only)"""
    g = np.random.default_rng(seed); T, o, u, (a, d) = texture(b); T = gaussian_filter(T, soft * u); T = np.pad(T, 2, mode="edge"); o = o + 2; c = C0 + middle; h, w = 120, 160; q = (np.arange(SS) + .5) / SS - .5; vv, uu = (np.arange(h)[:, None] + q).ravel(), (np.arange(w)[:, None] + q).ravel(); U, V = np.meshgrid(uu, vv); R = rays(np.c_[U.ravel(), V.ravel()], f, k1, c)
    size = np.array([(a + 1), (d + 1)]) if b[0] == "c" else np.array([a * 1.3 + .3, d * 1.3 + .3]); lo = -np.ones(2) if b[0] == "c" else -.3 * np.ones(2); box = lo + np.array([[0, 0], [1, 0], [1, 1], [0, 1], [.5, 0], [1, .5], [.5, 1], [0, .5]]) * size; F = pattern * (.8 * g.standard_normal((1, w)) + .6 * g.standard_normal((h, w))); out, C = [], []
    tries, best = 0, None
    while len(out) < n:
        push = far > 0 and len(out) % 2 == 1; ax = g.uniform(0, 2 * np.pi); M = (Ro.from_rotvec(np.radians(g.uniform(.2, 1) * tilt) * np.array([np.cos(ax), np.sin(ax), 0])) * Ro.from_rotvec([0, 0, np.radians(g.uniform(-20, 20))])).as_matrix(); Z = f / (s * (far if push else 1) * g.uniform(.8, 1.1)); mid = lo + size / 2; where = np.array([g.uniform(-.55, .55), g.uniform(-.42, .42), 1]) * Z
        P = np.c_[box - mid, np.zeros(8)] @ M.T + where; e = pixels(P, f, k1, c); inside = (e > 1).all() and (e[:, 0] < w - 2).all() and (e[:, 1] < h - 2).all()
        if b[0] == "c" and not inside: continue
        if push:  # of 40 places the one that reaches furthest into this picture corner
            q = len(out) // 2 % 4; reach = ((e - c) @ np.array([[1, 1], [-1, 1], [1, -1], [-1, -1]])[q]).max(); tries += 1
            if best is None or reach > best[0]: best = (reach, M, where)
            if tries < 40: continue
            M, where = best[1:]; tries, best = 0, None
        if b[0] == "a" and not ((e.mean(0) > 0).all() and e[:, 0].mean() < w and e[:, 1].mean() < h): continue  # partly outside is allowed
        N = M[:, 2]; k = (N @ where) / (R @ N); X = (R * k[:, None] - where) @ M; tx = (X[:, :2] + mid) * u + o - .5; hit = (tx[:, 0] > 0) & (tx[:, 1] > 0) & (tx[:, 0] < T.shape[1] - 1) & (tx[:, 1] < T.shape[0] - 1); I = cv2.remap(T, tx[:, 0].reshape(U.shape).astype(np.float32), tx[:, 1].reshape(U.shape).astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0.); I = I * hit.reshape(U.shape); back = gaussian_filter(g.standard_normal((h, w)), 9) * 9 * 2 * 150 - 200
        if scene > 0: back = (back - back.min()) / np.ptp(back) * scene - scene / 2 + contrast / 2  # hundredths of a kelvin from the coldest to the hottest place around the board
        A = I.reshape(h, SS, w, SS).mean((1, 3)); H = hit.reshape(h, SS, w, SS).astype(float).mean((1, 3)); im = gaussian_filter(A * contrast + (1 - H) * back, blur) + F + g.normal(0, noise, (h, w)); out.append(np.clip(29500 + im, 0, 65535).astype(np.uint16))
        if b[0] == "c": gx, gy = np.meshgrid(np.arange(a), np.arange(d)); Y = np.c_[np.c_[gx.ravel(), gy.ravel()] - mid, np.zeros(a * d)] @ M.T + where; C.append(pixels(Y, f, k1, c))
    return np.array(out), C
def stretched(im, each=True, low=1., high=99.):  # a straight line from counts to grey levels, so that no corner moves
    if not each: return (im / 256).round().astype(np.uint8), None
    L, H = np.percentile(im, [low, high], axis=(1, 2)); return np.clip((im - L[:, None, None]) * 255. / (H - L)[:, None, None], 0, 255).round().astype(np.uint8), np.c_[L, H]
def as_converter(im):  # scripts/convert/rosbag2_camera_imu.py 1.7, stretch(), line by line
    low, high = np.percentile(im, [0.5, 99.5]); margin = max((high - low) / 10, 1.0); low, high = float(low - margin), float(high + margin); return np.clip(np.rint((im.astype(np.float64) - low) * 255 / (high - low)), 0, 255).astype(np.uint8)
def target(b, up): a, d = (int(x) for x in b[1:].split("x")); return dict(type="checkerboard", rows=d, cols=a, square_size_m=.1) if b[0] == "c" else dict(type="aprilgrid", tag_rows=d, tag_cols=a, tag_size_m=.1, tag_spacing=.3, tag_border_bits=1, **({"upsample": int(up)} if up > 1 else {}), **SEP)
def step1(mscal, folder, im8, T, judge=False, area=0):
    D = folder + "/rec/mav0/cam0"; os.makedirs(D + "/data"); rows = ["#timestamp [ns],filename"]
    for i, x in enumerate(im8): n = f"{10**18 + i * 5 * 10**8}"; cv2.imwrite(f"{D}/data/{n}.png", x); rows.append(f"{n},{n}.png")
    open(D + "/data.csv", "w").write("\n".join(rows) + "\n"); open(D + "/sensor.yaml", "w").write("sensor_type: camera\nrate_hz: 2\nresolution: [%d, %d]\npixel_format: mono8\n" % (im8.shape[2], im8.shape[1])); W = folder + "/ws"
    def run(*q, ws=True): r = subprocess.run([mscal, *(["-w", W] if ws else []), *q], capture_output=True, text=True); return r.stdout + r.stderr
    def I(s, k):
        m = re.search(k + "_[0-9A-Z]*", s)
        if not m: sys.exit("the program said: " + s[-600:])
        return m.group(0)
    run("init", W, ws=False); s = I(run("sensor", "add", "cam", "--role", "camera"), "snr"); d = I(run("dataset", "import", folder + "/rec", "--bind", "cam0=" + s), "dat"); t = I(run("task", "create", "--kind", "camera_intrinsics", "--name", "x", "--sensor", s, "--dataset", d, "--set", "target=" + json.dumps(T), "--set", "max_views=300", "--set", "threads=1", "--validation", "holdout" if judge else "none"), "tsk"); said = run("task", "acceptance", t, "--threshold", f"radial_coverage={area:g}") if area else ""; o = run("run", t); r = re.search("run_[0-9A-Z]*", o); o += ("\n[area of use] " + said if said else "") + "\n[judged] " + run("validate", r.group(0)) if judge and r else ""; return o, (run("export", "--run", r.group(0), "--out", folder + "/out") if r else ""), folder + "/out"
if __name__ == "__main__":
    mscal, folder, b, s, n, seed = sys.argv[1:7]; kw = {q.split("=")[0]: float(q.split("=")[1]) for q in sys.argv[7:]}; TURN = int(kw.pop("turn", 2)); SQUARES = kw.get("squares", 1) > 0; SEP = {"separate_corners": int(kw["sep"])} if "sep" in kw else {}; im, C = make(b, float(s), int(n), int(seed), **kw); a8 = np.stack([as_converter(x) for x in im]) if kw.get("stretch", 1) == 2 else stretched(im, kw.get("stretch", 1) > 0)[0]; up = kw.get("up", 1.); o = dict(board=b, px=float(s), n=int(n), seed=int(seed), **kw)
    if b[0] == "c":
        E = []; a, d = target(b, 1)["cols"], target(b, 1)["rows"]
        for x, q in zip(a8, C):
            ok, p = cv2.findChessboardCorners(x, (a, d), flags=cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
            if ok: p = p[:, 0]; near = min(np.linalg.norm(np.diff(p.reshape(d, a, 2), axis=0), axis=2).min(), np.linalg.norm(np.diff(p.reshape(d, a, 2), axis=1), axis=2).min()); hw = int(np.clip(int(near * .4), 2, 11)); p = cv2.cornerSubPix(x, p.reshape(-1, 1, 2).copy(), (hw, hw), (-1, -1), (3, 30, .001))[:, 0]; E.append(min(np.sqrt(((p - q)**2).sum(1).mean() / 2), np.sqrt(((p[::-1] - q)**2).sum(1).mean() / 2)))
        o.update(found=len(E) / len(a8), corner=float(np.median(E)) if E else None)
    if b[0] == "c" and up > 1: a8 = np.stack([cv2.resize(x, None, fx=up, fy=up, interpolation=cv2.INTER_CUBIC) for x in a8])
    log, ex, out = step1(mscal, folder, a8, target(b, up), kw.get("judge", 0) > 0, kw.get("area", 0)); o["log"] = log[-5000:]; J = [os.path.join(q, x) for q, _, y in os.walk(out) for x in y if x.endswith(".json") and "report" not in x]; o["result"] = open(J[0]).read()[:3000] if J else ex[-300:]; print(json.dumps(o))
