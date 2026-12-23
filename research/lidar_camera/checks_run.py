"""Trial only (ADR-0010, stage B): the checks on every scene, by the list in README.md.  python3 checks_run.py OUT.jsonl [--part I N]"""
import argparse
import json
import pathlib
import time

import cv2
import numpy as np

import checks
import nid
import scene as sc
from scenes import SCENES

cv2.setNumThreads(1)
a = argparse.ArgumentParser(); a.add_argument("out"); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a = a.parse_args()
done = set()
for f in pathlib.Path(a.out).parent.glob(pathlib.Path(a.out).name + "*"):
    for l in f.read_text().split("\n"):
        try:
            done.add(tuple(json.loads(l)["key"]))
        except (ValueError, KeyError):
            pass
out = pathlib.Path(a.out if a.part[1] == 1 else f"{a.out}.{a.part[0]}")
diff = lambda p, q: [nid.error(*p, *q)[0], 100 * nid.error(*p, *q)[1]]  # degrees, cm
for k, (name, seed) in enumerate((n, s) for n in SCENES for s in (1, 2, 3, 4)):
    if k % a.part[1] != a.part[0] or (name, seed) in done:
        continue
    t0 = time.time()
    F = [nid.Frame(*f) for f in sc.Scene(seed, sc.Options(**{"same": .5, **SCENES[name]})).frames(7)]
    fit, held = F[:5], F[5:]
    g = np.random.default_rng([seed, 99]); u, v = g.standard_normal(3), g.standard_normal(3)
    s0 = nid.apply(np.r_[np.radians(2) * u / np.linalg.norm(u), .1 * v / np.linalg.norm(v)], sc.R_TRUE, sc.T_TRUE)
    ans = nid.solve(fit, sc.K, *s0)[:2]
    h = checks.halves(fit, sc.K, *s0)
    o = checks.other_starts(fit, sc.K, *ans)
    nf = checks.near_far(fit, sc.K, *ans)
    r = dict(key=[name, seed], error=diff(ans, (sc.R_TRUE, sc.T_TRUE)), halves=diff(*h), starts=[diff(q, ans) for q in o],
             near_far=None if nf is None else diff(nf, ans), small_changes=checks.small_changes(held, sc.K, *ans))
    r["refused_by"] = [n for n, bad in (("halves", r["halves"][0] > .3 or r["halves"][1] > 5), ("starts", any(d > .3 or c > 5 for d, c in r["starts"])),
                                        ("near_far: not known", nf is None), ("near_far", nf is not None and (r["near_far"][0] > .5 or r["near_far"][1] > 10))) if bad]
    r["s"] = round(time.time() - t0, 1)
    with out.open("a") as f:
        f.write("\n" * (f.tell() > 0) + json.dumps(r))
