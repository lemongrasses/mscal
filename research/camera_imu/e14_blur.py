"""Lost pictures between two found ones (within 0.4 s each side, turning 15 to 60 deg/s): which search settings find them? usage: e14_blur.py rig1|rig3 [n]"""
import csv, re, sys
from lab import *
n = sys.argv[1]; N = int(sys.argv[2]) if len(sys.argv) > 2 else 40; d = load(n)
O = DATA + "/own/" + {"rig1": "rig_live_20261222/20261222_153555_camera_imu", "rig3": "rig_live_20261222_3/20261222_165134_camera_imu"}[n] + "/mav0/cam0/"
F = [r[1] for r in csv.reader(open(O + "data.csv")) if not r[0].startswith("#")]; ft = np.array(d["frame_t"]); pt = np.array([p["t"] for p in d["poses"]]); m = np.array(d["imu"]); sp = np.degrees(np.linalg.norm(m[:, 1:4], axis=1))
C = [i for i in range(len(ft)) if np.abs(pt - ft[i]).min() > 1e-4 and ((pt < ft[i]) & (pt > ft[i] - .4)).any() and ((pt > ft[i]) & (pt < ft[i] + .4)).any() and 15 < np.interp(ft[i] - .02, m[:, 0], sp) < 60]
S = sorted(np.random.default_rng(0).choice(C, min(N, len(C)), replace=False)); f = [O + "data/" + F[i] for i in S]
print(n, len(C), "such pictures,", len(S), "looked at; example", f[len(f) // 2])
T = os.path.join(B, "in", "rig_target.json"); exe = os.path.join(W, "build", "headless", "bin", "mscal")
V = {"as the run": [], "half size": ["--fast"], "not separated": ["--set", "separate_corners=0"], "quad_sigma 0.8": ["--set", "quad_sigma=0.8"], "quad_sigma 1.5": ["--set", "quad_sigma=1.5"], "sharpening 1": ["--set", "decode_sharpening=1.0"], "1 tag is enough, hamming 3": ["--set", "min_detected_tags=1", "max_hamming=3"], "half size, not sep., 1 tag": ["--fast", "--set", "separate_corners=0", "min_detected_tags=1"]}
def r_fail(o, e): return "error" in e or not o.strip()
def go(k):
    r = subprocess.run(["nice", "-n", "10", exe, "detect", "--target", open(T).read(), *V[k], "--", *f], capture_output=True, text=True); return k, r.stdout, r.stderr
with ThreadPoolExecutor(4) as ex:
    for i, (k, o, e) in enumerate(ex.map(go, V)):
        if r_fail(o, e): print("NOT RUN:", k, e[:200]); continue
        if i == 0: print("raw:", o.splitlines()[:2], e[:200])
        c = [int(x) for l in o.splitlines() for x in re.findall(r"(\d+) points", l)][:len(f)]
        print(f"  {k:30s} found at least 12 corners in {sum(x >= 12 for x in c)} of {len(f)}, median of those {np.median([x for x in c if x >= 12] or [0]):.0f}", flush=True)
