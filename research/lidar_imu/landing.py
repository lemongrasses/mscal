"""Trial only (KI-52): the run and the verdict of LANDING.md. A stop does no harm: started again it makes only the missing rows.

    KI52_BIN=<folder with scans and mscal> MSCAL_DATASETS=... python3 landing.py run OUT [at once]
    ... python3 landing.py time OUT          alone, nothing else running on the cores
    ... python3 landing.py table OUT <folder that holds the Python package rosbags>
"""
import json
import pathlib
import shutil
import subprocess
import sys

import numpy as np

import faults
import quick_turns as qt
import recording as rec
import surroundings as s

s.SEEDS = range(311, 321)
HERE = pathlib.Path(__file__).resolve().parent
yes = lambda x: "HOLDS" if x else "FAILS"
within = lambda e, limit: bool(e) and all(abs(e[k]) <= v for k, v in limit.items())


def rows(folder): return [json.loads(f.read_text()) for f in sorted(folder.glob("*.json"))]


def time_alone(out):
    f = out / "time.json"; got = json.loads(f.read_text()) if f.exists() else {}
    for lidar in rec.LINES:
        if lidar in got: continue
        w = out / "time"; shutil.rmtree(w, ignore_errors=True); rec.write(w / "rec", "step2", lidar, 311); t = {k: [] for k in s.WAYS}
        for i, way in enumerate((*s.WAYS, *s.WAYS)): t[way].append(s.calculated(rec.program(w / "rec", w / f"w{i}", sets=s.WAYS[way])[0]))
        shutil.rmtree(w); got[lidar] = t; f.write_text(json.dumps(got)); print(lidar, t, flush=True)


def table(out, pkgs):
    clean, bad, timing = rows(out / "clean/rows"), rows(out / "faults/rows"), json.loads((out / "time.json").read_text()) if (out / "time.json").exists() else {}
    s.table(clean); print(); faults.table(bad); print()
    real = subprocess.run([sys.executable, HERE / "surroundings_real.py", "table", out / "hilti", pkgs], capture_output=True, text=True).stdout; print(real)
    lost = {"{motion}_{lidar}_{seed}".format(**r): (r["ways"]["new"]["told"].get("odometry") or {}).get("failed_pairs") for r in clean}; print("failed scans, new way, clean recordings:", {k: n for k, n in lost.items() if n != 0} or f"none in any of {len(lost)}")
    q = [("{motion}_{lidar}_{seed}".format(**r), r["ways"]["new"]["outcome"], [c[0] for c in r["ways"]["new"]["failed"] if c[1] != "advisory"], r["ways"]["new"]["error"], lost["{motion}_{lidar}_{seed}".format(**r)]) for r in clean] + [("{motion}_{lidar}_{seed}_{kind}".format(**r), r["outcome"], r["refused_by"], r["error"], None if r["failed"] is None else len(r["failed"])) for r in bad]
    for name, outcome, by, e, n in q:
        if outcome != "passed" or n: print(f"  {name}: {outcome}, {n} scans failed" + (f", {e['mm']:.1f} mm {e['deg']:.2f} deg off" + (" WRONG" if not within(e, qt.LIMIT) else "") if e else "") + (f"; refused by {len(by)}: {', '.join(by)}" if by else ""))
    block = [r for r in bad if r["kind"] == "blocked"]; refused = [r for r in block if r["outcome"] != "passed"]
    print(f"blocked LiDAR: {len(refused)} of {len(block)} refused, {sum(within(r['error'], qt.LIMIT) for r in refused)} of these with a right result")
    for x in sorted((out / "hilti").glob("*_new/ws/runs/*/run.json")): d = json.loads(x.read_text())["diagnostics"]; print("failed scans, new way,", x.parents[3].name, d["odometry"]["failed_pairs"], "of", d["scans"])
    if len(clean) != 60 or len(bad) != 72 or len(timing) != 3 or "\nTurning: " not in real: return print(f"INCOMPLETE: {len(clean)} of 60 clean, {len(bad)} of 72 with faults, {len(timing)} of 3 times, real {'there' if 'Turning: ' in real else 'missing'}: no verdict")
    new, old = [r["ways"]["new"] for r in clean], [r["ways"]["old"] for r in clean]; wrong = lambda e: bool(e) and not within(e, qt.LIMIT); put = [r for r in bad if not faults.KINDS[r["kind"]]]; slip = [r for r in bad if faults.KINDS[r["kind"]]]
    step2 = [r["ways"]["new"] for r in clean if r["motion"] == "step2"]; passes = lambda q: sum(r["outcome"] == "passed" for r in q); a = sum(r["outcome"] == "passed" and wrong(r["error"]) for r in new); b = sum(r["outcome"] == "passed" and wrong(r["error"]) for r in put)
    good = sum(within(r["error"], s.GOOD) for r in step2); worse = max(n["error"]["mm"] - o["error"]["mm"] if n["error"] and o["error"] else np.inf if o["error"] else -np.inf for n, o in zip(new, old)); found = [faults.found(r) for r in put]
    alarm = max(((r["told"].get("odometry") or {}).get("failed_fraction", 1.0)) for r in new); ratio = {k: np.mean(t["new"]) / np.mean(t["old"]) for k, t in timing.items()}
    v = [("1 no wrong result passes", a + b == 0, f"{a} of 60 clean, {b} of {len(put)} with foreign or blocked scans"), ("2 the cure is still there", good >= 29 and passes(step2) >= 27, f"step 2: {good} good, {passes(step2)} pass, of {len(step2)}"),
         ("3 no harm", worse <= 5, f"at most {worse:+.1f} mm farther off"), ("4 faults are counted", sum(x["found"] for x in found) == 300 == sum(x["put_in"] for x in found), f"{sum(x['found'] for x in found)} of {sum(x['put_in'] for x in found)}"),
         ("5 no false alarm", alarm <= .01, f"at most {100 * alarm:.2f} % of a clean recording"), ("6 a slip does not pass", passes(slip) == 0, f"{passes(slip)} of {len(slip)} pass"), ("7 time", max(ratio.values()) <= 1.25, ", ".join(f"{k} {x:.2f}" for k, x in ratio.items())),
         ("8 real, turning", "\nTurning: HOLDS" in real, ""), ("9 real, length", "\nLength: HOLDS" in real, "")]
    print("\n".join(f"{n}: {yes(ok)} {what}" for n, ok, what in v)); print("\nMAY LAND as a choice on trial" if all(ok for _, ok, _ in v) else "\nDOES NOT LAND: " + "; ".join(n for n, ok, _ in v if not ok))


if __name__ == "__main__":
    out = pathlib.Path(sys.argv[2]).resolve(); out.mkdir(parents=True, exist_ok=True)
    if sys.argv[1] == "table": table(out, sys.argv[3])
    elif sys.argv[1] == "time": time_alone(out)
    else:
        n = sys.argv[3] if len(sys.argv) > 3 else "4"; from concurrent.futures import ThreadPoolExecutor
        jobs = [(s.one, (out / "clean", m, l, x)) for x in s.SEEDS for l in rec.LINES for m in rec.MOTIONS] + [(faults.one, (out / "faults", m, l, x, k)) for x in faults.SEEDS for l in rec.LINES for m in rec.MOTIONS for k in faults.KINDS]
        def go(j):
            try: j[0](*j[1])
            except Exception as e: print("CRASHED", *j[1], repr(e), flush=True)
        with ThreadPoolExecutor(int(n)) as ex: list(ex.map(go, jobs))
        subprocess.run([sys.executable, HERE / "surroundings_real.py", "run", out / "hilti", "3"], check=True)
