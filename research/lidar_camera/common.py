"""Trial only (ADR-0010, stage B): what wrong_inputs.py and put_in_run.py share."""
import json
import pathlib

import numpy as np

import nid
import scene as sc


def finished(name):
    """Keys already in any file of this run; a line cut off by a stop is ignored."""
    keys = set()
    for f in pathlib.Path(name).parent.glob(pathlib.Path(name).name + "*"):
        for l in f.read_text().split("\n"):
            try:
                keys.add(tuple(json.loads(l)["key"]))
            except (ValueError, KeyError):
                pass
    return keys


def write(name, part, row):
    f = pathlib.Path(name if part[1] == 1 else f"{name}.{part[0]}")
    with f.open("a") as f:
        f.write("\n" * (f.tell() > 0) + json.dumps(row))


def diff(p, q):
    """[degrees, cm] between two answers (R, t)."""
    e = nid.error(*p, *q)
    return [e[0], 100 * e[1]]


def over(d, deg, cm):
    return d[0] > deg or d[1] > cm


def first_start(seed):
    """2 deg and 10 cm off the known answer, the same as in checks_run.py."""
    g = np.random.default_rng([seed, 99]); u, v = g.standard_normal(3), g.standard_normal(3)
    return nid.apply(np.r_[np.radians(2) * u / np.linalg.norm(u), .1 * v / np.linalg.norm(v)], sc.R_TRUE, sc.T_TRUE)
