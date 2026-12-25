"""Trial only (KI-52): scans that fit nowhere and slips, put into simulated recordings on purpose. Does the way `surroundings` count them as failed?

    KI52_BIN=<folder with scans and mscal> python3 faults.py one OUT step2 OS1-64 9021 foreign      kinds: see KINDS; seeds of 9001 and up are development
    ... python3 faults.py run OUT [at once]
    ... python3 faults.py table OUT
"""
import json
import pathlib
import shutil
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.spatial.transform import Rotation as Rot

import recording as rec

SEEDS, KINDS = (331, 332), {"foreign": None, "blocked": None, "slip": (30, .6), "slip10": (10, .3), "slip5": (5, .15), "slip2": (2, .05)}  # slips: degrees, metres
SECONDS, FOREIGN, BLOCKED = 60, 10, 15


def scans(folder): return sorted((pathlib.Path(folder) / "mav0/lidar0/data").glob("*.xyzit"))


def put_in(folder, kind, g, others):
    """foreign: ten scans, the first one among them, become scans of other rooms, each of another one and turned askew. blocked: the same for 15 scans in a row (1.5 s). slip: from one scan on the LiDAR sees
    everything turned and shifted, as if it had moved in its mount. Returns the numbers of the scans that must fail (slip: the scan it begins with)."""
    f = scans(folder); axis = lambda: (lambda v: v / np.linalg.norm(v))(g.standard_normal(3))
    if kind in ("foreign", "blocked"):
        at = np.r_[0, np.sort(g.choice(np.arange(20, len(f) - 20, 10), FOREIGN - 1, replace=False))] if kind == "foreign" else int(g.integers(len(f) // 4, 3 * len(f) // 4)) + np.arange(BLOCKED)
        for k, other in zip(at, others):
            a = np.fromfile(scans(other)[5], np.float32).reshape(-1, 5); R = Rot.from_euler("xyz", g.choice([-1, 1], 3) * g.uniform(25, 45, 3), degrees=True); a[:, :3] = R.apply(a[:, :3]); a.tofile(f[k])
        return [int(k) for k in at]
    deg, metres = KINDS[kind]; k = int(g.integers(len(f) // 4, 3 * len(f) // 4)); R, by = Rot.from_rotvec(np.radians(deg) * axis()), metres * axis()
    for x in f[k:]: a = np.fromfile(x, np.float32).reshape(-1, 5); a[:, :3] = R.apply(a[:, :3]) + by; a.tofile(x)
    return [k]


def other_rooms(w, motion, lidar, seed, n):
    to = [w / f"other{i}" for i in range(n)]
    for i, x in enumerate(to): rec.write(x, motion, lidar, 100 * seed + i, 2)
    return to


def one(out, motion, lidar, seed, kind):
    name = f"{motion}_{lidar}_{seed}_{kind}"; f = out / "rows" / f"{name}.json"; w = out / "work" / name
    if f.exists(): return
    shutil.rmtree(w, ignore_errors=True); path, m = rec.write(w / "rec", motion, lidar, seed, SECONDS)
    others = other_rooms(w, motion, lidar, seed, {"foreign": FOREIGN, "blocked": BLOCKED}.get(kind, 0))
    at = put_in(w / "rec", kind, np.random.default_rng([seed, 5, list(KINDS).index(kind)]), others); run, val = rec.program(w / "rec", w / "ws", sets=("odometry_map=surroundings",))
    row = dict(motion=motion, lidar=lidar, seed=seed, kind=kind, at=at, outcome=val["outcome"], refused_by=[c["id"] for c in val["checks"] if c["status"] == "failed" and c["check_class"] != "advisory"], message=run["message"], error=None, failed=None, rate_pairs=(run["diagnostics"] or {}).get("rate_pairs"))
    if run["result"]:
        t = np.genfromtxt(next((w / "ws/runs").glob("*/artifacts/lidar_trajectory.csv")), delimiter=",", names=True); row["failed"] = [int(k) for k in np.flatnonzero(t["pair_ok"] < .5)]
        if not KINDS[kind]: X = run["result"]["T_imu_lidar"]; row["error"] = dict(deg=float(np.degrees(np.linalg.norm(Rot.from_matrix(np.array(X["rotation"]).T @ rec.R_IL).as_rotvec()))), mm=float(1000 * np.linalg.norm(np.array(X["translation"]) - rec.T_IL)), ms=float(1000 * (run["result"]["timeshift_lidar_imu_s"] - rec.SHIFT)))
    shutil.rmtree(w); f.parent.mkdir(parents=True, exist_ok=True); f.with_suffix(".part").write_text(json.dumps(row)); f.with_suffix(".part").rename(f); print(name, found(row), row["outcome"], row["refused_by"], row["error"], flush=True)


def found(r):
    """Of the scans put in, how many count as failed (a slip: its scan or the one before or after it), and how many others do."""
    bad = set(r["failed"] or ()); near = {k + d for k in r["at"] for d in (-1, 0, 1)}
    hit = sum(k in bad for k in r["at"]) if not KINDS[r["kind"]] else int(bool(bad & near))
    return dict(put_in=len(r["at"]), found=hit, beside=len((bad & near) - set(r["at"])), elsewhere=len(bad - near))


def table(rows):
    for kind in KINDS:
        q = [(r, found(r)) for r in rows if r["kind"] == kind]
        if not q: continue
        e = [r["error"]["mm"] for r, _ in q if r["error"]]
        print(f"{kind}: {len(q)} recordings; put in {sum(x['put_in'] for _, x in q)}, found {sum(x['found'] for _, x in q)}, neighbours also failed {sum(x['beside'] for _, x in q)}, failed elsewhere {sum(x['elsewhere'] for _, x in q)}; passed {sum(r['outcome'] == 'passed' for r, _ in q)}" + (f"; place off at most {max(e):.1f} mm" if e else ""))


if __name__ == "__main__":
    out = pathlib.Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
    if sys.argv[1] == "one": one(out, sys.argv[3], sys.argv[4], int(sys.argv[5]), sys.argv[6])
    elif sys.argv[1] == "table": table([json.loads(x.read_text()) for x in sorted((out / "rows").glob("*.json"))])
    else:
        with ThreadPoolExecutor(int(sys.argv[3]) if len(sys.argv) > 3 else 4) as ex: list(ex.map(lambda j: one(out, *j), [(m, l, s, k) for s in SEEDS for l in rec.LINES for m in rec.MOTIONS for k in KINDS]))
