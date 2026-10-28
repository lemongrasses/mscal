"""Numeric tables of the calibration benchmark from results.jsonl (scripts/bench/bench.py): per kind, every
case, error distributions (median, 90th percentile, worst), validation outcome against the benchmark's
accuracy criteria, runtime and peak memory. Markdown on stdout.

usage: python3 -I scripts/bench/report.py <results.jsonl> [more.jsonl ...]  (later rows replace earlier ones of the same case)
"""
import collections
import json
import sys

import numpy as np

by_case = {}  # a later file's row replaces an earlier one with the same case (harness-fix reruns)
for f in sys.argv[1:]:
    for l in open(f):
        if l.strip():
            r = json.loads(l)
            by_case[r["case"]] = r
rows = list(by_case.values())
KINDS = ["camera_intrinsics", "imu_noise", "camera_imu", "lidar_camera", "lidar_imu"]


def q(values, p):
    v = [x for x in values if x is not None]
    return f"{np.percentile(v, p):.3g}" if v else "-"


def worst(values):
    v = [x for x in values if x is not None]
    return f"{max(v):.3g}" if v else "-"


def metric(r):
    e = r.get("error") or {}
    k = r["kind"]
    if k == "camera_intrinsics":
        return {"model diff RMS [px]": e.get("rms_px"), "model diff max [px]": e.get("max_px"), "|dfx| [%]": abs(e["dfx_pct"]) if e else None}
    if k == "imu_noise":
        n = [e.get(f"{s}_{a}_N_ratio") for s in ("gyro", "accel") for a in "xyz"] if e else []
        kk = [e.get(f"{s}_{a}_K_ratio") for s in ("gyro", "accel") for a in "xyz"] if e else []
        return {"worst |N/ref - 1|": max(abs(x - 1) for x in n) if n and None not in n else None,
                "worst |log2 K/ref|": max(abs(np.log2(x)) for x in kk) if kk and None not in kk else None}
    out = {"rotation [deg]": e.get("rot_deg"), "translation [mm]": e["trans_m"] * 1e3 if e else None}
    if "shift_s" in e:
        out["|time shift| [ms]"] = abs(e["shift_s"]) * 1e3
    return out


for kind in KINDS:
    rs = [r for r in rows if r["kind"] == kind]
    if not rs:
        continue
    print(f"\n## {kind} ({len(rs)} runs; revisions {sorted({r['revision'] for r in rs})})\n")
    # cases
    print("| Case | Status | Validation | Not passed (enabled checks) | Accurate | Result vs reference | Wall [s] | Peak RSS [MB] |")
    print("|---|---|---|---|---|---|---|---|")
    for r in rs:
        v = r.get("validation") or {}
        bad = ", ".join(f"{c['id']}({c['class'][0]})" for c in v.get("not_passed", []))
        t = r.get("timing") or {}
        msg = r.get("summary") or (r.get("message") or r.get("eval_error") or "")[:90]
        print(f"| {r['case']} | {r['status']} | {v.get('outcome', '-')} | {bad} | {r.get('accurate', '-')} | {msg} | "
              f"{t.get('wall_s', 0):.1f} | {t.get('max_rss_mb', 0):.0f} |")
    # distributions over succeeded runs with a reference
    ok = [r for r in rs if r["status"] == "succeeded" and r.get("error")]
    if ok:
        print("\n| Metric (succeeded runs with a reference) | n | median | 90th pct | worst |\n|---|---|---|---|---|")
        for m in metric(ok[0]).keys():
            vals = [metric(r).get(m) for r in ok]
            print(f"| {m} | {sum(v is not None for v in vals)} | {q(vals, 50)} | {q(vals, 90)} | {worst(vals)} |")
    # run outcome and validation vs accuracy
    status = collections.Counter(r["status"] for r in rs)
    print(f"\nRun outcomes: {dict(status)}\n")
    tab = collections.Counter()
    for r in rs:
        if r["status"] != "succeeded":
            continue
        acc = r.get("accurate")
        tab[((r.get("validation") or {}).get("outcome", "-"), "accurate" if acc else ("not accurate" if acc is False else "no reference"))] += 1
    outcomes = sorted({k[0] for k in tab})
    cols = ["accurate", "not accurate", "no reference"]
    print("| Validation \\ vs reference | " + " | ".join(cols) + " |\n|---|" + "---|" * len(cols))
    for o in outcomes:
        print(f"| {o} | " + " | ".join(str(tab[(o, c)]) for c in cols) + " |")
    fp = tab[("passed", "not accurate")]
    fn = sum(tab[(o, "accurate")] for o in outcomes if o != "passed")
    print(f"\nFalse positives (passed, not accurate): {fp}; false negatives (not passed, accurate): {fn}")
    walls = [r["timing"].get("wall_s") for r in rs if r.get("timing")]
    rss = [r["timing"].get("max_rss_mb") for r in rs if r.get("timing")]
    cpu = [r["timing"].get("user_s", 0) + r["timing"].get("sys_s", 0) for r in rs if r.get("timing")]
    print(f"Runtime (32-core PC): wall median {q(walls, 50)} s, worst {worst(walls)} s; CPU (user+sys) median {q(cpu, 50)} s, "
          f"worst {worst(cpu)} s; peak RSS median {q(rss, 50)} MB, worst {worst(rss)} MB")
