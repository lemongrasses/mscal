"""Trial only (ADR-0010, stage B): how far off the start value may be. The list is in README.md. One line of JSON per fit;
finished fits are not repeated, whichever part wrote them; a line cut off by a stop is ignored.
  python3 series.py OUT.jsonl [--part I N]     part I of N, one process per core"""
import argparse
import json
import pathlib
import time

import cv2
import numpy as np

import nid
import scene as sc
from scenes import FEW, SCENES, STARTS

cv2.setNumThreads(1)


def start(unit, size, i):
    """The start value of a job as a change x of the known answer."""
    d = np.random.default_rng([i, size, {"deg": 0, "cm": 1, "none": 2}[unit]]).standard_normal(3); d /= np.linalg.norm(d)
    return np.r_[np.radians(size) * d, 0, 0, 0] if unit == "deg" else np.r_[0, 0, 0, size / 100 * d]


a = argparse.ArgumentParser(); a.add_argument("out"); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a.add_argument("--places", type=int, default=5)
a.add_argument("--repeats", type=int, default=20); a = a.parse_args()
out = pathlib.Path(a.out if a.part[1] == 1 else f"{a.out}.{a.part[0]}")


def finished(name):
    keys = set()
    for f in pathlib.Path(name).parent.glob(pathlib.Path(name).name + "*"):
        for l in f.read_text().split("\n"):
            try:
                keys.add(tuple(json.loads(l)["key"]))
            except (ValueError, KeyError):
                pass
    return keys


done = finished(a.out)
jobs = [(n, "none", 0, i) for n in SCENES for i in range(4)] + [(n, u, v, i) for n in SCENES for u, v in (FEW if "kind" in SCENES[n] else STARTS) for i in range(a.repeats)]
cache = (None, None)
for k, (name, unit, size, i) in enumerate(jobs):
    if k % a.part[1] != a.part[0] or (name, unit, size, i) in done:
        continue
    seed = 1 + i % 4  # four different scenes of each kind
    if cache[0] != (name, seed):
        cache = ((name, seed), [nid.Frame(*f) for f in sc.Scene(seed, sc.Options(**{"same": .5, **SCENES[name]})).frames(a.places)])
    x = start(unit, size, i)
    t0 = time.time()
    R, t, info = nid.solve(cache[1], sc.K, *nid.apply(x, sc.R_TRUE, sc.T_TRUE))
    e = nid.error(R, t, sc.R_TRUE, sc.T_TRUE)
    with out.open("a") as f:
        f.write("\n" * (f.tell() > 0) + json.dumps(dict(key=[name, unit, size, i], seed=seed, places=a.places, deg=e[0], cm=100 * e[1], R=R.tolist(), t=t.tolist(), nid=info[-1][1], s=round(time.time() - t0, 1))))
