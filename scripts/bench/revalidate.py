"""Regression of the validation changes (benchmark plan, addendum 1): re-validates the sealed benchmark runs with
the current binary (new validation records; the runs are not touched, so accuracy and solver success are
those of the baseline by construction) and pairs each baseline outcome with the new one.

usage: python3 -I scripts/bench/revalidate.py --mscal <binary> --out <revalidation.jsonl> <results.jsonl> ...
           [--kinds camera_intrinsics,lidar_camera,camera_imu,lidar_imu]
"""
import argparse
import glob
import json
import os
import subprocess

ap = argparse.ArgumentParser()
ap.add_argument("--mscal", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--kinds", default="camera_intrinsics,lidar_camera,camera_imu,lidar_imu")
ap.add_argument("results", nargs="+")
args = ap.parse_args()
kinds = set(args.kinds.split(","))

by_case = {}
for f in args.results:
    for line in open(f):
        r = json.loads(line)
        by_case[r["case"]] = (r, os.path.dirname(f))
done = set()
if os.path.exists(args.out):
    done = {json.loads(l)["case"] for l in open(args.out)}
with open(args.out, "a") as out:
    for case, (r, root) in by_case.items():
        if r["kind"] not in kinds or "run_id" not in r or case in done:
            continue
        runs = glob.glob(f"{root}/ws/*/runs/{r['run_id']}/run.json")
        if not runs:
            continue
        ws = os.path.dirname(os.path.dirname(os.path.dirname(runs[0])))
        env = dict(os.environ, MSCAL_WORKSPACE=ws)
        p = subprocess.run([args.mscal, "validate", r["run_id"]], env=env, capture_output=True, text=True)
        vals = sorted(glob.glob(f"{ws}/validations/*.json"), key=os.path.getmtime)
        v = json.load(open(vals[-1])) if vals else {}
        new = {"outcome": v.get("outcome", "not_run"), "validator": f"{v.get('validator_id', '')} {v.get('validator_version', '')}",
               "not_passed": [{"id": c["id"], "class": c["check_class"], "status": c["status"], "value": c.get("value")}
                              for c in v.get("checks", []) if c["status"] != "passed" and c.get("enabled", True)],
               "accuracy_acceptance": (v.get("data") or {}).get("accuracy_acceptance"),
               "quality": (v.get("data") or {}).get("quality"),
               "area_of_use": (v.get("data") or {}).get("area_of_use")} if v.get("run_id") == r["run_id"] else {"outcome": "not_run",
                                                                                                        "message": p.stdout[-300:]}
        row = {"case": case, "kind": r["kind"], "dataset": r["dataset"], "variant": r["variant"], "status": r["status"],
               "baseline_outcome": (r.get("validation") or {}).get("outcome"), "new": new, "accurate": r.get("accurate"),
               "error": r.get("error"), "summary": r.get("summary")}
        out.write(json.dumps(row, default=float) + "\n")
        out.flush()
        print(f"{case:<60} {row['baseline_outcome']!s:<12} -> {new['outcome']:<12} acc={r.get('accurate')!s:<5} "
              f"{', '.join(c['id'] for c in new.get('not_passed', []) if c['class'] != 'advisory')[:80]}", flush=True)
