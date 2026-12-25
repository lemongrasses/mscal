"""Trial only (KI-52): part 1 of SURROUNDINGS.md. The old and the new way of the odometry on the same simulated recordings. Every row once.

    KI52_BIN=<folder with scans and mscal> python3 surroundings.py run OUT [at once]
    ... python3 surroundings.py one OUT step2 OS1-64 9001 [seconds]      any seed (9001 and up: development, in no table)
    ... python3 surroundings.py table OUT
"""
import os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import datetime
import hashlib
import json
import pathlib
import shutil
import sys
import traceback
from concurrent.futures import ThreadPoolExecutor

import numpy as np

import quick_turns as qt
import recording as rec

SEEDS, WAYS = range(301, 311), {"old": ("odometry_map=last_scans",), "new": ("odometry_map=surroundings",)}
GOOD = dict(deg=.25, mm=15.0, ms=2.0)


def calculated(run):
    """Seconds from the start of the calculation to its end, by the run's own record: without making, reading in and checking the recording."""
    at = [datetime.datetime.fromisoformat(run[k].replace("Z", "+00:00")) for k in ("started_at", "finished_at")]; return (at[1] - at[0]).total_seconds()


def one(out, motion, lidar, seed, seconds=None):
    name = f"{motion}_{lidar}_{seed}"; f = out / "rows" / f"{name}.json"; w = out / "work" / name
    if f.exists(): return
    shutil.rmtree(w, ignore_errors=True); path, m = rec.write(w / "rec", motion, lidar, seed, seconds); row = dict(motion=motion, lidar=lidar, seed=seed, wall=rec.off_the_walls(w / "rec", path), ways={},
        sums={k: hashlib.sha256((rec.BIN / k).read_bytes()).hexdigest()[:16] for k in ("mscal", "scans")})
    for way, sets in WAYS.items():
        run, val = rec.program(w / "rec", w / way, sets=sets); d = run["diagnostics"] or {}
        r = row["ways"][way] = dict(outcome=val["outcome"], failed=[[c["id"], c["check_class"], c["value"]] for c in val["checks"] if c["status"] == "failed"], message=run["message"], seconds=round(calculated(run), 1), error=None,
                                    version=[run["algorithm_version"], val["validator_version"], run["software_version"]], settings=run["settings"].get("odometry_map"),
                                    told={k: d.get(k) for k in ("excitation_rad_s", "angular_acceleration_excitation_rad_s2", "residual_rms_rad_s", "accel", "segments", "odometry")})
        if run["result"]:
            t = next((w / way / "runs").glob("*/artifacts/lidar_trajectory.csv")); (out / "paths").mkdir(exist_ok=True); shutil.copy(t, out / "paths" / f"{name}_{way}.csv"); r["error"] = qt.compare(run, np.genfromtxt(t, delimiter=",", names=True), path, m)
    shutil.rmtree(w); f.parent.mkdir(exist_ok=True); f.with_suffix(".part").write_text(json.dumps(row)); f.with_suffix(".part").rename(f)
    print(name, " | ".join(f"{k} {r['outcome']} " + ("no result" if not r["error"] else f"{r['error']['deg']:.2f} deg {r['error']['mm']:.1f} mm {r['error']['ms']:+.1f} ms") + f" {[c[0] for c in r['failed'] if c[1] != 'advisory']} {r['seconds']:.0f} s" for k, r in row["ways"].items()), flush=True)


def table(rows, paused=()):
    within = lambda r, limit: bool(r["error"]) and all(abs(r["error"][k]) <= v for k, v in limit.items()); passed = lambda r: r["outcome"] == "passed"; wrong = lambda r: bool(r["error"]) and not within(r, qt.LIMIT)
    got = {}
    for motion in rec.MOTIONS:
        for way in WAYS:
            for lidar in [*rec.LINES, "all"]:
                q = [r["ways"][way] for r in rows if r["motion"] == motion and lidar in (r["lidar"], "all")]
                if not q: continue
                e = [r["error"] for r in q if r["error"]]; col = lambda k: np.array([x[k] for x in e]); s = lambda k: " ".join(f"{v:.3f}" for v in np.median(col(k), 0)); why = {}
                for r in q:
                    for c in r["failed"]:
                        if c[1] != "advisory": why[c[0]] = why.get(c[0], 0) + 1
                g = got[motion, way, lidar] = dict(n=len(q), passed_wrong=sum(passed(r) and wrong(r) for r in q), good=sum(within(r, GOOD) for r in q), passed=sum(map(passed, q)), right_refused=sum(not passed(r) and bool(r["error"]) and not wrong(r) for r in q))
                if not e: print(f"{motion} {lidar:7s} {way}: {len(q)} rows, no result in any; refused by {why or 'none'}"); continue
                print(f"{motion} {lidar:7s} {way}: " + ", ".join(f"{k.replace('_', ' ')} {v}" for k, v in g.items()) + f"; off, middle (largest): {np.median(col('mm')):.1f} ({col('mm').max():.1f}) mm, {np.median(col('deg')):.3f} ({col('deg').max():.3f}) deg, {np.median(abs(col('ms'))):.2f} ({abs(col('ms')).max():.2f}) ms; turns x {s('turn')}, moves x {s('move')}, against the gyro x {s('turn_gyro')}; refused by {why or 'none'}")
    a, b = got.get(("step2", "new", "all")), got.get(("step3", "new", "all")); both = [(r["ways"]["old"], r["ways"]["new"]) for r in rows]
    worse = [n["error"]["mm"] - o["error"]["mm"] if n["error"] and o["error"] else np.inf if o["error"] else -np.inf for o, n in both]; yes = lambda x: "HOLDS" if x else "FAILS"
    if (a or {}).get("n") != 30 or (b or {}).get("n") != 30: return print(f"\nINCOMPLETE: {len(rows)} of 60 rows, no verdict")
    held = [r for r in rows if "{motion}_{lidar}_{seed}".format(**r) in paused]; both = [(r["ways"]["old"], r["ways"]["new"]) for r in rows if "{motion}_{lidar}_{seed}".format(**r) not in paused]; ratio = np.median([n["seconds"] / o["seconds"] for o, n in both])
    print(f"\nSide 1 (step 2, {a['n']} rows): {yes(a['passed_wrong'] == 0 and a['good'] >= 29 and a['passed'] >= 27)}: passed and wrong {a['passed_wrong']} (0), good {a['good']} (29 or more), passed {a['passed']} (27 or more)")
    print(f"Side 2 (step 3, {b['n']} rows): {yes(b['passed_wrong'] == 0 and b['passed'] >= 27)}: passed and wrong {b['passed_wrong']} (0), passed {b['passed']} (27 or more); right and refused {b['right_refused']}")
    print(f"No harm: {yes(max(worse) <= 5)}: the place at most {max(worse):+.1f} mm farther off than with the old way (5)\nTime: {yes(ratio <= 1.25)}: {ratio:.2f} times as long, the middle of {len(both)} (1.25); new way {np.median([n['seconds'] for _, n in both]):.0f} s, old way {np.median([o['seconds'] for o, _ in both]):.0f} s, several at once; left out because of a pause: {len(held)}")


if __name__ == "__main__":
    out = pathlib.Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
    if sys.argv[1] == "one": one(out, sys.argv[3], sys.argv[4], int(sys.argv[5]), *map(float, sys.argv[6:]))
    elif sys.argv[1] == "table": table([json.loads(f.read_text()) for f in sorted((out / "rows").glob("*.json"))], (out / "held.txt").read_text().split() if (out / "held.txt").exists() else ())
    else:
        jobs = [(m, l, s) for s in SEEDS for l in rec.LINES for m in rec.MOTIONS]
        def go(j):
            try: one(out, *j)
            except Exception: print("CRASHED", *j, traceback.format_exc(), flush=True)  # the others go on; start again for the missing rows only
        with ThreadPoolExecutor(int(sys.argv[3]) if len(sys.argv) > 3 else 5) as ex: list(ex.map(go, jobs))
