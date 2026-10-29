"""IMU noise regression (benchmark plan, addendum 1): the re-run windows' N/K/B must equal the baseline's (the
algorithm change only adds diagnostics); then the separate white-noise / random-walk verdicts per window,
against the K spread the benchmark found. Markdown on stdout.

usage: python3 -I scripts/bench/compare_imu.py <baseline results.jsonl> <new results.jsonl>
"""
import glob
import json
import os
import sys

base = {json.loads(l)["case"]: json.loads(l) for l in open(sys.argv[1]) if json.loads(l)["kind"] == "imu_noise"}
new = [json.loads(l) for l in open(sys.argv[2])]
root = os.path.dirname(sys.argv[2])
identical = 0
print("| Window | hours | estimates vs baseline | validation | white noise | random walk | worst K/ref | why random walk is not established |")
print("|---|---|---|---|---|---|---|---|")
for r in new:
    b = base[r["case"]]
    same = all(abs((r["error"][k] or 0) - (b["error"][k] or 0)) <= 1e-12 * max(1.0, abs(b["error"][k] or 0))
               for k in r["error"] if k.endswith(("_ratio", "_B")) and isinstance(b["error"].get(k), (int, float)))
    identical += same
    ws = glob.glob(f"{root}/ws/*/runs/{r['run_id']}/run.json")[0].rsplit("/runs/", 1)[0]
    v = json.load(open(sorted(glob.glob(ws + "/validations/*.json"), key=os.path.getmtime)[-1]))
    q = v["data"]["quality"]
    ks = [r["error"][f"{s}_{a}_K_ratio"] for s in ("gyro", "accel") for a in "xyz"]
    worst = max(ks, key=lambda x: abs(__import__("math").log2(x)) if x else 0)
    why = "; ".join(f"{c['id'].replace('random_walk_', '')} {c['value']:.2f}" for c in v["checks"]
                    if c["id"].startswith("random_walk_") and c["status"] != "passed" and isinstance(c.get("value"), (int, float))) or "-"
    print(f"| {r['case'].split('[')[1][:-1]} | {r.get('hours', 0):.1f} | {'identical' if same else 'DIFFERENT'} | {v['outcome']} | "
          f"{'reliable' if q['white_noise']['reliable'] else 'not reliable'} | {q['random_walk']['assessment']} | {worst:.2f} | {why} |")
print(f"\nEstimates identical to the baseline in {identical} of {len(new)} windows.")
