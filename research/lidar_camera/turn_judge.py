"""Trial only (ADR-0010): sets the limit of turn_check.py, or judges with a limit already fixed (TURN_CHECK.md).  python3 turn_judge.py OUT.jsonl limit|judge [LIMIT]"""
import json
import pathlib
import sys

import numpy as np

name, what = pathlib.Path(sys.argv[1]), sys.argv[2]
R = [json.loads(l) for f in sorted(name.parent.glob(name.name + "*")) for l in f.read_text().split("\n") if l.strip()]
value = lambda r: float(np.median(r["left"])) if len(r["left"]) >= 10 else None
LIDARS, LEVELS = sorted({r["key"][0] for r in R}, key=lambda n: int(n[4:])), ("none", "0.02 / 0.5", "0.05 / 1", "0.1 / 4")
print("runs", len(R), "seeds", sorted({r["key"][1] for r in R}), "not known", sum(value(r) is None for r in R))
at = lambda level: np.sort([value(r) for r in R if r["key"][2] == level and value(r) is not None])
if what == "limit":
    calm, bad = at(0), at(2); n, b = calm[int(np.ceil(.9 * len(calm))) - 1], bad[int(np.floor(.2 * len(bad)))]
    limit = float(np.sqrt(n * b)) if b > n else float(n); print("90 %% of the calm runs are at or under %.4f, 80 %% of the 0.05 runs at or over %.4f; LIMIT %.4f deg" % (n, b, limit))
else:
    limit = float(sys.argv[3])
for d in LIDARS:
    for k, level in enumerate(LEVELS):
        q = [r for r in R if r["key"][0] == d and r["key"][2] == k]; v = np.array([value(r) for r in q if value(r) is not None]); m = np.array([r["mounting_error"] for r in q])
        print(f"{d:8s} {level:11s} n {len(q)} alarm {int((v > limit).sum())} not known {len(q) - len(v)} | disagreement median {np.median(v):.3f} range {v.min():.3f} to {v.max():.3f} | size alone {np.median([np.median(r['size']) for r in q]):.3f} | mounting turn from the pictures off by {np.median(m):.2f} (max {m.max():.2f}), against the answer {np.median([r['mounting_against_answer'] for r in q]):.2f}, answer itself off by {np.median([r['error'][0] for r in q]):.2f}")
one = [r for r in R if r["key"][0] == LIDARS[0] and r["key"][2] == 0]; e = np.concatenate([r["camera_error"] for r in one]); s = np.concatenate([r["sd"] for r in one]); t = np.concatenate([r["turn"] for r in one])
print("camera turn error per pair [deg], n %d: 10/25/50/75/90 %% %s, largest %.2f; under 0.05: %.0f %%; calculated deviation median %.3f; turns %.1f to %.1f" % (len(e), np.percentile(e, [10, 25, 50, 75, 90]).round(3), e.max(), 100 * (e < .05).mean(), np.median(s), t.min(), t.max()))
for d in LIDARS:
    q = np.concatenate([r["lidar_error"] for r in R if r["key"][0] == d and r["key"][2] == 0]); print(d, "LiDAR turn error per pair without added error: median %.3f, largest %.3f" % (np.median(q), q.max()))
