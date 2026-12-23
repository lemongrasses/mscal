"""Trial only (ADR-0010, sections 6 and 7): what a run can measure about its own answer, and the wrong results put in.
Figures only. The limits are set later, from synthetic scenes and building drives, and written into the note before held-out data is opened."""
import itertools

import numpy as np

import nid


def put_in():
    """The 72 wrong results of the note: (group, name, x) with x = turn [rad] and shift [m] in camera axes, for nid.apply."""
    out = []
    for deg, ax, s in itertools.product((1, 2, 3), range(3), (1, -1)):
        x = np.zeros(6); x[ax] = s * np.radians(deg); out.append(("turn", f"{'xyz'[ax]} {s * deg:+d} deg", x))
    for cm, ax, s in itertools.product((15, 25, 40), range(3), (1, -1)):
        x = np.zeros(6); x[3 + ax] = s * cm / 100; out.append(("shift", f"{'xyz'[ax]} {s * cm:+d} cm", x))
    for cm, depth, ax, s in itertools.product((15, 25, 40), (5, 10, 20), (1, 0), (1, -1)):
        a = s * cm / 100 / depth; x = np.zeros(6); x[ax] = a
        x[3 if ax == 1 else 4] = -a * depth if ax == 1 else a * depth
        out.append(("pair", f"turn {'xy'[ax]} {np.degrees(a):+.2f} deg, cancels at {depth} m", x))
    return out


def halves(frames, K, R, t):
    """Fits of the first and of the second half of the places, both from the same start value."""
    m = len(frames) // 2
    return [nid.solve(f, K, R, t)[:2] for f in (frames[:m], frames[m:])]


def other_starts(frames, K, R, t, n=4, deg=2.0, m=.1, seed=0):
    g = np.random.default_rng(seed); out = []
    for _ in range(n):
        a, b = g.standard_normal(3), g.standard_normal(3)
        x = np.r_[np.radians(deg) * a / np.linalg.norm(a), m * b / np.linalg.norm(b)]
        out.append(nid.solve(frames, K, *nid.apply(x, R, t))[:2])
    return out


def near_far(frames, K, R, t, split=10.0):
    """Turn from far points, then shift from near points with that turn. None = not known: nothing near, or nothing far."""
    sel = [f.visible(K, R, t) for f in frames]
    z = np.concatenate([(f.P[s] @ R.T + t)[:, 2] for f, s in zip(frames, sel)])
    if min((z < split).sum(), (z >= split).sum()) < 2000:
        return None
    Rf, _, _ = nid.solve(frames, K, R, t, blurs=(2, 0), free=(0, 1, 2), depth=(split, np.inf))
    _, tn, _ = nid.solve(frames, K, Rf, t, blurs=(2, 0), free=(3, 4, 5), depth=(0, split))
    return Rf, tn


def small_changes(held, K, R, t, deg=.25, m=.1):
    """Levinson and Thrun's test on frames that took no part in the fit: share of the 728 small changes that make the cost worse."""
    sel = [f.visible(K, R, t) for f in held]
    c0 = nid.nid(held, sel, K, R, t)[0]; worse = 0
    for d in itertools.product((-1, 0, 1), repeat=6):
        if any(d):
            worse += nid.nid(held, sel, K, *nid.apply(np.array(d) * ([np.radians(deg)] * 3 + [m] * 3), R, t))[0] > c0
    return worse / 728
