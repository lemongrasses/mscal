"""KI-58, second trial, simulated part. usage: judge2.py <new|known>: <prefix>_fixed.txt and .err (repaired) against <prefix>_proper.txt (first trial).
new: seeds 9 to 24 of 24 run, judged. known: seeds 1 to 8, only to try this script"""
import re, sys
pre = sys.argv[1]; first, last, total = (9, 24, 24) if pre == "new" else (1, 8, 8); O = "build/steps/ki58/"
def read(f):
    s = open(f).read(); r = {}
    for m in re.finditer(r"(radtan|fisheye) seed (\d+):.*?factor (\S+?)/(\S+?),.*?\n.*?linear.*?\n.*?\n  ceres  +rot +(\S+) deg +trans +(\S+) mm +shift +(\S+) ms.*?\n  ceres perturbed +rot +(\S+) deg +trans +(\S+) mm +shift +(\S+) ms", s): r[m[1], int(m[2])] = [float(x) for x in m.groups()[2:]]
    return r
a, b = read(f"{O}{pre}_proper.txt"), read(f"{O}{pre}_fixed.txt"); said = [x[7:] for x in open(f"{O}{pre}_fixed.err").read().splitlines() if x.startswith("KI-58: ")]
order = [(l, s) for l in ("radtan", "fisheye") for s in range(1, total + 1)]; K = [k for k in order if k[1] >= first]
assert sorted(b) == sorted(order) and all(k in a for k in K), (len(a), len(b)); assert len(said) == 2 * len(order), len(said); assert [k for k in b] == order, "order of the sessions"
tol = (None, None, 1e-4, .01, .01, 1e-4, .01, .01); off = [k for k in K if any(abs(a[k][i] - b[k][i]) > 1.0001 * tol[i] for i in range(2, 8)) or any(abs(b[k][i] / a[k][i] - 1) > .01 for i in (0, 1))]
mine = [(k, said[2 * order.index(k) + j]) for k in K for j in (0, 1)]; bad = [x for x in mine if not x[1].startswith("noise estimated in 4 of 4 passes (")]
print(f"as before: {len(K) - len(off)} of {len(K)}", off, "| same to every printed digit:", sum(a[k][2:] == b[k][2:] for k in K)); print(f"runs {len(mine)}, estimated in every pass and at the end not at the stop: {len(mine) - len(bad)}")
for x in bad[:5]: print(*x)
print("example:", *mine[0]); print("CONDITIONS 1 (simulated part) and 2 (as before):", not bad, not off)
