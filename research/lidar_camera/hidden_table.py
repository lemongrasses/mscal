"""Trial only (KI-45): table and verdict of hidden_truth.py by HIDDEN.md.  python3 hidden_table.py OUT.jsonl"""
import json
import pathlib
import sys

import numpy as np

name = pathlib.Path(sys.argv[1]); R = [json.loads(l) for f in sorted(name.parent.glob(name.name + "*")) for l in f.read_text().split("\n") if l.strip()]
FEW = 200  # fewer points than this in a row are shown, not judged
all_ok = True; print("runs", len(R), "seeds", sorted({r["key"][2] for r in R}))
for cam, lidar in sorted({tuple(r["key"][:2]) for r in R}):
    q = [r for r in R if tuple(r["key"][:2]) == (cam, lidar)]; C = {k: np.sum([r["count"][k] for r in q], 0) for k in q[0]["count"]}; bad = []; print(f"\n{cam} {lidar}: time per place old {np.mean([r['ms']['old'] for r in q]):.0f} ms, new {np.mean([r['ms']['new'] for r in q]):.0f} ms")
    for what, limit in (("ground", 5), ("wall", 5), ("edge", 20), ("things", None)):
        parts = {k.split()[1]: v for k, v in C.items() if k.split()[0] == what and len(v) == 6}; rows = [("all" if limit == 20 else None, np.sum([v for b, v in parts.items() if b != "40-100"], 0))] if limit == 20 else []; rows += list(parts.items())
        for band, v in rows:
            if band and v[0]:
                o, n = 100 * v[1] / v[0], 100 * v[2] / v[0]; judged = limit is not None and bool(v[0] >= FEW) and (band == "all" if limit == 20 else band != "40-100"); fail = bool(judged and n > limit); bad += [f"{what} {band}"] * fail
                print(f"  {what:7s} {band:7s} visible {v[0]:7d} dropped old {o:5.1f} % new {n:5.1f} %{'' if judged else '  (not judged)'}{'  OVER' if fail else ''}")
    h = np.sum([v for k, v in C.items() if len(v) == 6], 0); o, n = 100 * h[4] / max(h[3], 1), 100 * h[5] / max(h[3], 1); fail = bool(n > 10); bad += ["hidden passed"] * fail; g = C["all ground"]
    print(f"  hidden points {h[3]:7d} passed old {o:5.1f} % new {n:5.1f} %{'  OVER' if fail else ''}\n  ground kept, hidden ones counted too: old {100 * g[1] / g[0]:.1f} % new {100 * g[2] / g[0]:.1f} %")
    print("  of the points that pass, truly hidden: old %.1f %% new %.1f %%" % tuple(100 * h[a] / (h[a] + h[0] - h[b]) for a, b in ((4, 1), (5, 2))))
    if cam == "2400 px" and lidar.startswith("OS1") and g[2] < g[1]:
        bad.append("ground kept fell")
    all_ok &= not bad; print("  ->", "passes" if not bad else "MISSES: " + ", ".join(bad))
print("\nSTEP 1", "PASSES" if all_ok else "MISSES")
