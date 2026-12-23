"""Trial only (ADR-0010, stage B): do the checks see the 72 wrong results? By the list in WRONG_INPUTS.md.  python3 put_in_run.py OUT.jsonl [--part I N]"""
import argparse
import time

import cv2
import numpy as np

import checks
import nid
import scene as sc
from common import diff, finished, first_start, over, write
from scenes import SCENES


def main():
    a = argparse.ArgumentParser(); a.add_argument("out"); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a = a.parse_args()
    done = finished(a.out); known = (sc.R_TRUE, sc.T_TRUE)
    entries = [("own", "own answer", np.zeros(6))] + checks.put_in()
    cache = (None,)
    for k, (name, seed, e) in enumerate((n, s, e) for n in ("64 lines",) for s in (1, 2, 3, 4) for e in range(len(entries))):
        if k % a.part[1] != a.part[0] or (name, seed, e) in done:
            continue
        if cache[0] != (name, seed):
            F = [nid.Frame(*f) for f in sc.Scene(seed, sc.Options(**{"same": .5, **SCENES[name]})).frames(7)]
            s0 = first_start(seed)
            cache = ((name, seed), F[:5], F[5:], nid.solve(F[:5], sc.K, *s0)[:2], checks.halves(F[:5], sc.K, *s0))
        _, fit, held, own, h = cache
        t0 = time.time()
        group, what, x = entries[e]
        ans = nid.apply(x, *own)
        o = checks.other_starts(fit, sc.K, *ans)
        nf = checks.near_far(fit, sc.K, *ans)
        r = dict(key=[name, seed, e], group=group, what=what, error=diff(ans, known), halves=[diff(q, ans) for q in h], starts=[diff(q, ans) for q in o],
                 near_far=None if nf is None else diff(nf, ans), small_changes=checks.small_changes(held, sc.K, *ans))
        r["refused_by"] = [n for n, bad in (("halves", any(over(d, .3, 5) for d in r["halves"])), ("starts", any(over(d, .3, 5) for d in r["starts"])),
                                            ("near_far: not known", nf is None), ("near_far", nf is not None and over(r["near_far"], .5, 10))) if bad]
        r["s"] = round(time.time() - t0, 1)
        write(a.out, a.part, r)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
