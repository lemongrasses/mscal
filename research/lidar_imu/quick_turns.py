"""Trial only (KI-52): the counted run of QUICK_TURNS.md. Every row once; what is there is not made again.

    KI52_BIN=<folder with scans and mscal> python3 quick_turns.py run OUT [at once]      all 60 rows and the 9 of part 2
    ... python3 quick_turns.py one OUT step2 OS1-64 9001 [seconds]                       one row, any seed (9001 and up: development, in no table)
    ... python3 quick_turns.py table OUT
"""
import hashlib
import os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import json
import pathlib
import shutil
import sys
import time
import traceback
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.spatial.transform import Rotation as Rot

import recording as rec

SEEDS, LIMIT = range(201, 211), dict(deg=1.0, mm=30.0, ms=5.0)  # the program's own limits between its two halves
# Part 2, the checks of the explanation: step 2 with 64 lines, seeds 201 to 203. What is changed in the recording, and the settings of the program.
CHECKS = {"five passes": ({}, ("odometry_passes=5",)), "20 sweeps a second": (dict(sweep=.05, period=.05), ()), "scans that take no time": (dict(sweep=0), ())}
# The IMU's x, y, z are nearly the way the camera looks, its right and down: turns about them are tilt sideways, nod, left and right.


def compare(run, traj, path, m):
    """How far the result is from the known answer, and how much the LiDAR's path turns against the true one and against the gyro."""
    R, p = (np.array(run["result"]["T_imu_lidar"][k]) for k in ("rotation", "translation")); shift = run["result"]["timeshift_lidar_imu_s"]
    d = 1000 * (p - rec.T_IL); out = dict(deg=float(np.degrees(np.linalg.norm(Rot.from_matrix(R.T @ rec.R_IL).as_rotvec()))), mm=float(np.linalg.norm(d)), place=d.tolist(), ms=1000 * (shift - rec.SHIFT))
    T = traj["t_s"]; Q = Rot.from_quat(np.c_[traj["qx"], traj["qy"], traj["qz"], traj["qw"]]); X = np.c_[traj["x"], traj["y"], traj["z"]]  # times count from the first IMU row
    t, M, c = path; at = T + m[0, 0] + rec.SHIFT; k = np.clip(np.searchsorted(t, at) - 1, 0, len(t) - 2); u = ((at - t[k]) / rec.STEP)[:, None]
    L, x = Rot.from_matrix(M @ rec.R_CL), c + M @ rec.T_CL; L, x = L[k] * Rot.from_rotvec((L[k].inv() * L[k + 1]).as_rotvec() * u), x[k] + u * (x[k + 1] - x[k])
    steps = lambda R, p: ((R[:-1].inv() * R[1:]).as_rotvec(), R[:-1].inv().apply(p[1:] - p[:-1])); (wo, vo), (wt, vt) = steps(Q, X), steps(L, x)
    slope = lambda a, b: ((a * b).sum(0) / (b * b).sum(0)).tolist(); I = rec.R_IL
    out |= dict(turn=slope(wo @ I.T, wt @ I.T), turn_left_deg=float(np.degrees(np.sqrt(((wo - wt) ** 2).sum(1).mean()))), move=slope(vo @ I.T, vt @ I.T), move_left_mm=float(1000 * np.sqrt(((vo - vt) ** 2).sum(1).mean())))
    g = m[:, 1:4] - run["result"]["gyro_bias_rad_s"]; s = np.r_[[np.zeros(3)], np.cumsum((g[1:] + g[:-1]) / 2 * np.diff(m[:, 0])[:, None], axis=0)]
    at = np.stack([np.interp(T + shift, m[:, 0] - m[0, 0], s[:, a]) for a in range(3)], 1); return out | dict(turn_gyro=slope(wo @ R.T, at[1:] - at[:-1]))


def one(out, motion, lidar, seed, seconds=None, check=""):
    change, sets = CHECKS.get(check, ({}, ())); name = f"{motion}_{lidar}_{seed}" + ("_" + check.replace(" ", "_") if check else ""); f = out / "rows" / f"{name}.json"; w = out / "work" / name
    if f.exists(): return
    shutil.rmtree(w, ignore_errors=True); path, m = rec.write(w / "rec", motion, lidar, seed, seconds, **change); wall = rec.off_the_walls(w / "rec", path); t0 = time.time()
    run, val = rec.program(w / "rec", w / "ws", sets=sets); d = run["diagnostics"] or {}
    row = dict(motion=motion, lidar=lidar, seed=seed, check=check, outcome=val["outcome"], failed=[[c["id"], c["check_class"], c["value"]] for c in val["checks"] if c["status"] == "failed"], message=run["message"],
               version=[run["algorithm_version"], val["validator_version"], run["software_version"]], sums={k: hashlib.sha256((rec.BIN / k).read_bytes()).hexdigest()[:16] for k in ("mscal", "scans")}, seconds=round(time.time() - t0), wall=wall, error=None,
               told={k: d.get(k) for k in ("excitation_rad_s", "angular_acceleration_excitation_rad_s2", "residual_rms_rad_s", "accel", "segments", "odometry")})
    if run["result"]:
        t = next((w / "ws" / "runs").glob("*/artifacts/lidar_trajectory.csv")); (out / "paths").mkdir(exist_ok=True); shutil.copy(t, out / "paths" / f"{name}.csv")
        row["error"] = compare(run, np.genfromtxt(t, delimiter=",", names=True), path, m)
    shutil.rmtree(w); f.parent.mkdir(exist_ok=True); f.with_suffix(".part").write_text(json.dumps(row)); f.with_suffix(".part").rename(f)
    e = row["error"]; print(name, row["outcome"], "no result" if not e else f"{e['deg']:.2f} deg {e['mm']:.0f} mm {e['ms']:+.1f} ms", [c[0] for c in row["failed"] if c[1] != "advisory"], f"{row['seconds']} s", flush=True)


def table(rows):
    wrong = lambda r: bool(r["error"]) and any(abs(r["error"][k]) > v for k, v in LIMIT.items()); passed = lambda r: r["outcome"] == "passed"
    wide = lambda r: max(np.mean(r["error"]["turn"]), np.mean(r["error"]["move"])) > 1.02  # the path too wide, as the rule has it
    for motion in rec.MOTIONS:
        for lidar in rec.LINES:
            q = sorted((r for r in rows if (r["motion"], r["lidar"], r["check"]) == (motion, lidar, "")), key=lambda r: r["seed"])
            if not q: continue
            e = [r["error"] for r in q if r["error"]]; both, off = sum(passed(r) and wrong(r) for r in q), sum(map(wrong, q)); col = lambda k: np.array([x[k] for x in e]); s = lambda k: " ".join(f"{v:.3f}" for v in np.median(col(k), 0))
            word = f"PASSES AND WRONG {both} of {len(q)}: " + ("shown" if both >= 2 else "seen once" if both else "not seen") + "; " + ("nothing wrong" if not off else f"wrong {off}, " + ("every wrong one refused" if not both else f"{off - both} of them refused"))
            print(f"\n{motion}, {lidar}: {word}; right and refused {sum(not passed(r) and bool(r['error']) and not wrong(r) for r in q)}; no result {sum(not r['error'] for r in q)}")
            print(f"  passed {sum(map(passed, q))}; path too wide in {sum(bool(r['error']) and wide(r) for r in q)}, in those that pass and are wrong {sum(passed(r) and wrong(r) and wide(r) for r in q)}")
            print(f"  off, middle (largest): place {np.median(col('mm')):.0f} ({col('mm').max():.0f}) mm, turn {np.median(col('deg')):.2f} ({col('deg').max():.2f}) deg, time {np.median(abs(col('ms'))):.1f} ({abs(col('ms')).max():.1f}) ms; largest that passed {max([x['error']['mm'] for x in q if passed(x)], default=0):.0f} mm")
            why = {}
            for r in q:
                for c in r["failed"]:
                    if c[1] != "advisory": why[c[0]] = why.get(c[0], 0) + 1
            print("  refused by:", why or "none"); print(f"  the path against the true one, IMU's x y z (looks, right, down): turns x {s('turn')}, moves x {s('move')}; left over {np.median(col('turn_left_deg')):.2f} deg, {np.median(col('move_left_mm')):.1f} mm; turns against the gyro x {s('turn_gyro')}")

    print("\nPart 2, step2 OS1-64: swing too wide by (right and down, their mean) and place off along the view, for each seed")
    for check in ("", *CHECKS):
        for r in sorted((r for r in rows if (r["motion"], r["lidar"], r["check"]) == ("step2", "OS1-64", check) and r["seed"] < 204), key=lambda r: r["seed"]):
            e = r["error"]; print(f"  {check or 'as counted':24s} {r['seed']}  " + ("no result" if not e else f"{100 * (np.mean(e['move'][1:]) - 1):+.1f} %  {e['place'][0]:+.0f} mm, in all {e['mm']:.0f} mm, {r['outcome']}"))


if __name__ == "__main__":
    out = pathlib.Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
    if sys.argv[1] == "one": one(out, sys.argv[3], sys.argv[4], int(sys.argv[5]), *map(float, sys.argv[6:]))
    elif sys.argv[1] == "table": table([json.loads(f.read_text()) for f in sorted((out / "rows").glob("*.json"))])
    else:
        jobs = [(m, l, s, "") for s in SEEDS for l in rec.LINES for m in rec.MOTIONS] + [("step2", "OS1-64", s, c) for c in CHECKS for s in SEEDS[:3]]  # mixed, so that the large recordings do not all lie on the disk at once
        def go(j):
            try: one(out, *j[:3], check=j[3])
            except Exception: print("CRASHED", *j, traceback.format_exc(), flush=True)  # the others go on; start again for the missing rows only
        with ThreadPoolExecutor(int(sys.argv[3]) if len(sys.argv) > 3 else 5) as ex: list(ex.map(go, jobs))
