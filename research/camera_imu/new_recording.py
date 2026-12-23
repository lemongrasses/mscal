"""What is run on a new recording of the rig, in order. What each answers, its limits and times: docs/evidence/when_new_recordings_arrive.md. Recordings are only read.
usage, with <recording> = its folder and <name> = a short name of your own (no old dump is overwritten):
  1. new_recording.py count <mscal> <calibration in use .json> <recording>            does it count? shows no result
  2. new_recording.py methods <mscal> <calibration in use .json> <recording> <name>   the three methods. Only after 1 is written down
  3. new_recording.py look <name>                                                     focal length by the accelerometer, correlation measures, T5
  4. new_recording.py push <name>                                                     only for a recording made with and without the push in turns of 30 s
  5. new_recording.py camera <calibration in use .json> <recording> <name> <run.json> T4; run.json: the program's calibration run of this recording"""
import glob, itertools, os, shutil, subprocess, sys, tempfile, time
os.environ.setdefault("LEFT", ".25")  # the rule of aprilgrid_crossing_stated.md
import json, numpy as np
from lab import B, W, TOOL, cam_in_imu, diff, load, solve
HERE = os.path.dirname(os.path.abspath(__file__)); LINKS = os.path.join(W, "build", "new_recordings"); TARGET = os.path.join(B, "in", "rig_target.json")
def listing(path): return [(p, os.lstat(p).st_size, os.lstat(p).st_mtime_ns) for r, d, f in os.walk(path) for p in sorted(os.path.join(r, x) for x in d + f)]
def unchanged(path, before): print("the recording is unchanged" if listing(path) == before else "THE RECORDING'S FOLDER HAS CHANGED: stop and say so")
def links(rec, name):  # pictures by a link, nothing copied
    d = f"{LINKS}/links_{name}/mav0"; os.makedirs(d, exist_ok=True)
    if not os.path.islink(d + "/cam0"): os.symlink(os.path.join(rec, "mav0", "cam0"), d + "/cam0")
    return os.path.dirname(d)
def dump(path, intr, name, new):
    out = f"{B}/dump/{name}.json"
    if os.path.exists(out): sys.exit(f"{out} is there already: take another name")
    p = subprocess.run([TOOL, "dump", path, os.path.abspath(intr), TARGET, out, "8"], capture_output=True, text=True, cwd=B); print((p.stdout + p.stderr).strip().splitlines()[-1]); p.check_returncode()
def program(binary, intr, rec, name):  # default settings, a workspace of its own that is removed again
    I = json.load(open(intr)); I = I.get("values", I); T = json.load(open(TARGET)); T["edge_margin_px"] = 0; os.makedirs(LINKS, exist_ok=True); top = tempfile.mkdtemp(dir=LINKS); ws = top + "/ws"; env = dict(os.environ, MSCAL_WORKSPACE=ws, OMP_NUM_THREADS="8"); i = I["intrinsics"]; out = []
    def cli(*a, ok=True):
        p = subprocess.run([binary, *a], env=env, capture_output=True, text=True)
        if ok and p.returncode: sys.exit(f"{' '.join(a[:2])} failed: {p.stderr[-300:]}")
        return p.stdout
    try:
        open(top + "/cam.yaml", "w").write(f"cam0:\n  camera_model: pinhole\n  distortion_model: radtan\n  distortion_coeffs: {I['distortion']['coefficients']}\n  intrinsics: {[i['fx'], i['fy'], i['cx'], i['cy']]}\n  resolution: [{I['width']}, {I['height']}]\n")
        cli("init", ws); cli("sensor", "add", "cam0", "--role", "camera"); cli("sensor", "add", "imu0", "--role", "imu"); cli("params", "import", top + "/cam.yaml", "--format", "kalibr_camchain", "--kind", "camera_intrinsics", "--sensor", "cam0", "--source-type", "reference_dataset"); par = cli("params", "list").split()[0]
        cli("dataset", "import", rec, "--bind", "cam0=cam0", "--bind", "imu0=imu0")
        for label, more in (("today", ["--set", "threads=8"]), ("refined", ["--set", "refine=ceres", "--set", "threads=1"]), ("gyro attitude", ["--set", "threads=8", "--algorithm", "camera_imu.gyro_attitude"])):
            s = time.time(); cli("task", "create", "--kind", "camera_imu", "--sensor", "cam0", "--sensor", "imu0", "--dataset", "latest", "--set", "target=" + json.dumps(T), "--input", f"intrinsics={par}", *more); cli("run", "latest", ok=False); v = cli("validate", "latest", ok=False)
            r = json.load(open(max(glob.glob(ws + "/runs/*/run.json"), key=os.path.getmtime))); bad = [" ".join(l.split()[1:6]) for l in v.splitlines() if l.split()[:1] == ["failed"]]; x = r["result"] or {}
            out.append(dict(label=label, algorithm=r["algorithm_id"] + " " + r["algorithm_version"], status=r["status"], message=r["message"], result=r["result"], diagnostics=r["diagnostics"], failed=bad))
            place = f"camera seen from the IMU {np.round(10 * cam_in_imu(dict(R_ci=x['T_cam_imu']['rotation'], t_ci=x['T_cam_imu']['translation'])), 1).tolist()} mm" if r["status"] == "succeeded" else r["message"][:200]
            print(f"{label:14s} {r['algorithm_id']} {r['algorithm_version']}: {place}; failed checks: {bad or 'none'} ({time.time() - s:.0f} s)", flush=True)
        os.makedirs(LINKS, exist_ok=True); json.dump(out, open(f"{LINKS}/{name}_methods.json", "w"))
    finally: shutil.rmtree(top)
def even(d):  # times by an even count where the IMU's stamps are arrivals in bunches
    m = np.array(d["imu"]); i = np.arange(len(m)); return dict(d, imu=np.c_[np.polyval(np.polyfit(i, m[:, 0], 1), i), m[:, 1:]].tolist()) if np.percentile(np.diff(m[:, 0]), 5) < .005 else d
def look(name):
    import gyroatt as ga
    from concurrent.futures import ProcessPoolExecutor
    ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002  # as the program
    d = load(name); l = solve(name, threads=8)["linear"]; D = ga.Data(d); g = ga.run(D, l); F = ga.lever(D, g["fit"], g["p"], g["Cp"], scale="focal"); f, s = float(F["focal"]), float(F["focal_std"])
    print(f"focal length by the accelerometer: {D.f / (1 + f):.0f} +- {D.f * s:.0f} px (mean of fx and fy; the calibration's {D.f:.0f}). The spread is stated, not proven", flush=True)
    argv, sys.argv = sys.argv, ["x", "none"]; import e65_measures as m; r = m.dumped(name); q = m.measure(r); sys.argv = argv
    print(f"correlation: today's check {q['M0']:.3f} ({'passes' if q['M0'] >= .9 else 'does not pass'} 0.90) | INFORMATION ONLY, M1 {q['M1']:.3f}, {q['left']} of {q['pairs']} pairs left out: {'at least' if q['M1'] >= .91 else 'under'} 0.91", flush=True)
    sys.argv = ["x", LINKS]; import e54_crossings as cr, e55_pieces_crossings as pieces
    N = cr.picture_names(name); ft = np.array(d["frame_t"]); P = d["poses"][::20]; J = [(dict(x=np.array(p["px"], float), X=np.array(p["X"], float), ids=np.array(p["ids"])), N[int(np.argmin(abs(ft - p["t"])))]) for p in P]
    side = np.median([np.linalg.norm(p["x"][k + 1] - p["x"][k]) for p, _ in J for k in range(0, len(p["ids"]) - 1) if p["ids"][k] % 4 == 0 and p["ids"][k + 1] == p["ids"][k] + 1])
    with ProcessPoolExecutor(8) as ex:
        R = list(ex.map(cr.one, J, chunksize=2)); share = sum(len(r[0]["ids"]) for r in R) / sum(r[4] for r in R); print(f"crossings, every 20th picture: {share:.0%} fitted (80 % asked), tags' sides {side:.0f} px (40 asked): the rule {'takes' if share >= .8 and side >= 40 else 'does NOT take'} this recording", flush=True)
        g = dict(status="succeeded", result=dict(camera=d["camera"], T_cam_imu=dict(rotation=np.array(l["R_ci"]).tolist()), gyro_bias_rad_s=np.array(l["gyro_bias"]).tolist(), timeshift_cam_imu_s=l["shift_s"])); f = f"{LINKS}/{name}_start.json"; json.dump([g], open(f, "w")); print("T5 (half right, middle -30 %, a tenth newly wrong; under 20 badly wrong ones: decides nothing):"); pieces.pieces(name, f, ex)
def push(name):
    import gyroatt as ga
    ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002; argv, sys.argv = sys.argv, ["x", "none"]; src = open(HERE + "/e63_push.py").read().split('if sys.argv[1] == "sim"')[0]; E = {}; exec(src, E); sys.argv = argv
    d = even(load(name)); s = solve(name, threads=8)["linear"]; D = ga.Data(d); t, w, a, R, b = D.ti, D.w, D.a, np.array(s["R_ci"]), np.array(s["gyro_bias"]); tp = D.t + s["shift_s"]; i = np.clip(np.searchsorted(tp, t), 1, len(tp) - 1); view = np.minimum(np.abs(tp[i] - t), np.abs(tp[i - 1] - t)) <= d["frame_dt"] / 2; Q = ga.attitude(t, w, b)[0]
    def forward(A, Z): q = (t >= A) & (t < Z); return E["number"](t[q], w[q], a[q], b, R, view[q], Q[q])[2] if view[q].sum() > 500 else np.nan
    found = []
    for length in np.arange(27, 36.1, 1):  # where the changes lie: found from the push alone, the lever arm is not looked at
        for start in np.arange(t[0], t[0] + 2 * length, 1.):
            n = int((t[-1] - start) // length)
            if n < 8 or t[-1] - start - n * length > 2 * length: continue
            v = np.array([forward(start + k * length, start + (k + 1) * length) for k in range(n)]); gap = abs(np.nanmedian(v[::2]) - np.nanmedian(v[1::2])) - np.nanstd(v[::2]) - np.nanstd(v[1::2])
            if gap > 0: found.append((gap, start, length))
    if not found: return print("no turns with and without a push are found in this recording: nothing is decided")
    top = max(x[0] for x in found); _, start, length = min((x for x in found if x[0] >= .97 * top), key=lambda x: (round((x[1] - t[0]) / x[2]), -x[0]))  # of equally good ones the earliest, so that no turn is lost
    v = np.array([forward(start + k * length + 2, start + (k + 1) * length - 2) for k in range(int((t[-1] - start) // length))]); pushed = np.arange(len(v)) % 2 == (0 if np.nanmedian(v[::2]) > np.nanmedian(v[1::2]) else 1); dist, turn = np.full(len(v), np.inf), np.full(len(v), np.nan); print(f"turns of {length:.0f} s from {start - t[0]:.0f} s on; 2 s at each change are left out"); place = lambda x: np.array(x["R_ci"]).T @ x["t_ci"]
    for k in range(len(v)):
        A, Z = start + k * length + 2, start + (k + 1) * length - 2; sel = (tp >= A) & (tp < Z); q = view & (t >= A) & (t < Z); turn[k] = np.sqrt(np.linalg.eigvalsh((w[q] - b).T @ (w[q] - b) / max(1, q.sum()))[0])
        try: dist[k] = 1e3 * np.linalg.norm(place(ga.run(D, s, sel=sel)) - place(ga.run(D, s, sel=~sel)))
        except Exception as e: print(f"  piece {k}: no lever arm ({type(e).__name__}), ranked as the worst")
        print(f"  piece {k:2d} {'pushed' if pushed[k] else 'turned'}: forward {v[k]:.2f} m/s2, turning {turn[k]:.2f} rad/s, lever arm {dist[k]:.1f} mm from the rest")
    A, Z = pushed, ~pushed; ratio = lambda p: np.median(dist[p]) / np.median(dist[~p]); mine = ratio(A); n = int(A.sum()); deals = [ratio(np.isin(np.arange(len(v)), c)) for c in itertools.combinations(range(len(v)), n)]; p = float(np.mean(np.array(deals) <= mine)); tu = [np.median(turn[A]), np.median(turn[Z])]
    c = [np.nanmin(v[A]) >= .45 and np.nanmax(v[Z]) <= .25, abs(tu[0] - tu[1]) <= .2 * max(tu), mine <= .5, p <= .01]; enough = n >= 6 and len(v) - n >= 6
    print(f"1. pushed at least {np.nanmin(v[A]):.2f} (0.45 asked), the others at most {np.nanmax(v[Z]):.2f} (0.25): {'met' if c[0] else 'MISSED'}\n2. turning {tu[0]:.2f} and {tu[1]:.2f} rad/s (within 20 %): {'met' if c[1] else 'MISSED'}\n3. lever arm's distance {np.median(dist[A]):.1f} against {np.median(dist[Z]):.1f} mm (at most half): {'met' if c[2] else 'MISSED'}\n4. by chance {p:.4f} (0.01): {'met' if c[3] else 'MISSED'}")
    print("->", f"UNDECIDED: only {n} and {len(v) - n} pieces, 6 of each asked" if not enough else "UNDECIDED: 1 or 2 is missed" if not (c[0] and c[1]) else "PUSHING HELPS the lever arm" if c[2] and c[3] else "NO HELP SHOWN")
def camera(intr, rec, name, run):
    from concurrent.futures import ProcessPoolExecutor
    top = links(rec, name); os.makedirs(top + "/mav0/imu0", exist_ok=True); t = [int(l.split(",")[0]) for l in open(rec + "/mav0/cam0/data.csv") if l[0].isdigit()]
    with open(top + "/mav0/imu0/data.csv", "w") as f: f.write("#timestamp [ns],wx,wy,wz,ax,ay,az\n"); [f.write(f"{q},0,0,0,0,0,9.8\n") for q in range(min(t) - 10**8, max(t) + 10**8, 10**7)]  # made up: the tool asks for an IMU, the corners do not use it
    dump(top, intr, "i" + name, True); r = json.load(open(run)); r = r.get("run", r); s = r["selection"]; print("the program's own result: fx", round(r["result"]["intrinsics"]["fx"], 1))
    sys.argv = ["x", LINKS]; import e54_crossings as cr
    d = load("i" + name); k = d["camera"]["intrinsics"]; c = np.r_[k["fx"], k["fy"], k["cx"], k["cy"], d["camera"]["distortion"]["coefficients"]]; ft = np.array(d["frame_t"]); keep = set(s["calibration_frames"]); S = []
    for p in d["poses"]:
        f = int(np.argmin(abs(ft - p["t"]))); R = np.array(p["R_ct"])
        if f in keep: S.append(dict(X=np.array(p["X"], float), x=np.array(p["px"], float), ids=np.array(p["ids"]), rv=cr.cv2.Rodrigues(R)[0], tv=(-R @ np.array(p["p_tc"])).reshape(3, 1), f=f, t=p["t"]))
    with ProcessPoolExecutor(8) as ex: cr.calibration(name, ex, S, c)
    print("T4 (rows M0): the crossings' error at least 30 % under the program's corners'; their fx within 24 px of 2389; at least 80 % fitted")
if __name__ == "__main__":
    a = sys.argv[1:]
    if not a or a[0] not in ("count", "methods", "look", "push", "camera"): sys.exit(__doc__)
    began = time.time(); rec = {"count": 3, "methods": 3, "camera": 2}.get(a[0]); rec = os.path.abspath(a[rec]) if rec else None; before = listing(rec) if rec else None
    if a[0] == "count": subprocess.run([sys.executable, HERE + "/e41_which_count.py", a[1], a[2], TARGET, rec], check=True, cwd=W)
    elif a[0] == "methods": links(rec, a[4]); program(os.path.abspath(a[1]), a[2], rec, a[4]); dump(rec, a[2], a[4], True)
    elif a[0] == "look": look(a[1])
    elif a[0] == "push": push(a[1])
    else: camera(a[1], rec, a[3], a[4])
    if rec: unchanged(rec, before)
    print(f"took {time.time() - began:.0f} s", time.strftime("%H:%M"))
