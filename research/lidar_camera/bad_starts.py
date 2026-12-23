"""Trial only (ADR-0010, stage B): the start-value fits that ended wrong, through the checks, by the list in BAD_STARTS.md.
  python3 bad_starts.py SERIES.jsonl OUT.jsonl [--part I N]     SERIES as given to series.py"""
import argparse
import json
import pathlib
import time

import cv2
import numpy as np

import checks
import nid
import scene as sc
from common import diff, finished, over, write
from scenes import SCENES


def start(unit, size, i):
    """As in series.py, which cannot be imported (it runs)."""
    d = np.random.default_rng([i, size, {"deg": 0, "cm": 1, "none": 2}[unit]]).standard_normal(3); d /= np.linalg.norm(d)
    return np.r_[np.radians(size) * d, 0, 0, 0] if unit == "deg" else np.r_[0, 0, 0, size / 100 * d]


def main():
    a = argparse.ArgumentParser(); a.add_argument("series"); a.add_argument("out"); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a = a.parse_args()
    known = (sc.R_TRUE, sc.T_TRUE); wrong = {}
    for f in pathlib.Path(a.series).parent.glob(pathlib.Path(a.series).name + "*"):
        for l in f.read_text().split("\n"):
            r = json.loads(l) if l.strip() else None
            if r and "kind" not in SCENES[r["key"][0]] and r["key"][1] != "none" and over([r["deg"], r["cm"]], .5, 10):
                wrong[tuple(r["key"])] = r
    done = finished(a.out); cache = (None, None)
    if a.part[0] == 0:
        print(len(wrong), "wrong fits", flush=True)
    for k, key in enumerate(sorted(wrong, key=lambda q: (q[0], q[3] % 4, q[1:]))):
        if k * a.part[1] // len(wrong) != a.part[0] or key in done:  # neighbours share a scene, so a part takes neighbours
            continue
        t0 = time.time()
        name, unit, size, i = key; r = wrong[key]
        if cache[0] != (name, r["seed"]):
            cache = ((name, r["seed"]), [nid.Frame(*f) for f in sc.Scene(r["seed"], sc.Options(**{"same": .5, **SCENES[name]})).frames(7)])
        fit, held = cache[1][:5], cache[1][5:]
        ans = (np.array(r["R"]), np.array(r["t"]))
        h = checks.halves(fit, sc.K, *nid.apply(start(unit, size, i), *known))
        o = checks.other_starts(fit, sc.K, *ans)
        nf = checks.near_far(fit, sc.K, *ans)
        q = dict(key=list(key), error=diff(ans, known), halves=diff(*h), half_errors=[diff(p, known) for p in h], halves_to_answer=[diff(p, ans) for p in h], starts=[diff(p, ans) for p in o],
                 near_far=None if nf is None else diff(nf, ans), small_changes=checks.small_changes(held, sc.K, *ans))
        q["refused_by"] = [n for n, bad in (("halves", over(q["halves"], .3, 5)), ("starts", any(over(d, .3, 5) for d in q["starts"])),
                                            ("near_far: not known", nf is None), ("near_far", nf is not None and over(q["near_far"], .5, 10))) if bad]
        q["halves_to_answer_refuse"] = any(over(d, .3, 5) for d in q["halves_to_answer"])
        q["s"] = round(time.time() - t0, 1)
        write(a.out, a.part, q)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
