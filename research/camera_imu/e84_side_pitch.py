"""How far inside the tags do the corners lie, without a lens model and without a pose: the side of a tag against the distance to the same corner of its neighbour. The check on e77/e83. docs/evidence/rig_recordings_20261224.md.
usage: e84_side_pitch.py <dump>..."""
import sys
from lab import *
for n in sys.argv[1:]:
    d = load(n); S = []; L = []
    for p in d["poses"]:
        if len(p["ids"]) != 144: continue
        o = np.argsort(p["ids"]); x = np.array(p["px"], float)[o].reshape(6, 6, 4, 2); X = np.array(p["X"], float)[o].reshape(6, 6, 4, 3); r = []
        for a, b, x_, X_ in ((x[:, :-1], x[:, 1:], (0, 1, 3, 2), None), (x[:-1], x[1:], (0, 3, 1, 2), None)):
            A, B = (X[:, :-1], X[:, 1:]) if a.shape[0] == 6 else (X[:-1], X[1:]); i, j, k, l = x_
            side = lambda q: (np.linalg.norm(q[..., i, :] - q[..., j, :], axis=-1) + np.linalg.norm(q[..., k, :] - q[..., l, :], axis=-1)) / 2
            seen = (side(a) + side(b)) / 2 / np.linalg.norm(b - a, axis=-1).mean(-1); true = (side(A) + side(B)) / 2 / np.linalg.norm(B - A, axis=-1).mean(-1); r.append((1 - seen / true).mean()); L.append(side(a).mean())
        S.append(np.mean(r))
    S = np.array(S); print(f"{n:10s} {len(S):5d} whole boards, side {np.median(L):.0f} px: the tag looks {np.median(S):.2%} smaller, {np.median(S) / 2:.2%} of the side or {np.median(S) / 2 * np.median(L):.2f} px at each corner")
