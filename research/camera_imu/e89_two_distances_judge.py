"""Applies the rule of docs/evidence/camera_imu_two_distances.md to the sessions of e87_two_distances.py. Written while they ran, before any of their numbers was read (the first session's, 2.3 m, was known). usage: e89_two_distances_judge.py"""
import json, os, sys
import numpy as np
from lab import B
D = json.load(open(os.path.join(B, "out", "two_distances.json"))); S = range(100, 120); M = {"One": "2.3_2.3", "Two": "2.0_2.8", "Guide": "2.5_2.5"}
R = {m: [D.get(f"{k}_{s}") for s in S] for m, k in M.items()}
for m, r in R.items():
    if None in r: print(f"{m}: {sum(x is None for x in r)} sessions missing"); 
if any(None in R[m] for m in M): sys.exit("not all sessions are there: nothing is decided")
get = lambda m, w, k: np.array([x[w][k] for x in R[m]], float); rms = lambda v: float(np.sqrt(np.mean(np.square(v))))
for m in M:
    f, fw = get(m, "true", "focal_px"), get(m, "wrong", "focal_px"); c = abs(np.median(f) - np.median(fw)) / 2400
    print(f"{m:5s} focal length found, error: middle {np.median(f):+.1f} px, RMS {rms(f):.1f}, largest {abs(f).max():.1f}, stated {np.median(get(m, 'true', 'focal_std_px')):.1f} | with 1 % too long given: middle {np.median(fw):+.1f}, RMS {rms(fw):.1f} | control: middles {c:.3%} apart {'ok' if c <= .001 else 'MISSED'} (each session at most {abs(f - fw).max() / 2400:.3%})")
    print(f"      place, RMS mm: true focal length held {rms(get(m, 'true', 'place_mm')):.1f}, 1 % too long held {rms(get(m, 'wrong', 'place_mm')):.1f}, found: {rms(get(m, 'true', 'place_focal_mm')):.1f} and {rms(get(m, 'wrong', 'place_focal_mm')):.1f}")
    print(f"      checks met: true {int(get(m, 'true', 'ok').sum())} of 20, 1 % too long {int(get(m, 'wrong', 'ok').sum())} | weakest turning, lowest {get(m, 'true', 'turning').min():.2f}, correlation, lowest {get(m, 'true', 'corr').min():.2f} | whole board {np.mean([x['whole'] for x in R[m]]):.1%}, pictures kept {np.mean([x['kept'] for x in R[m]]):.0%} | halves, place, middle: true {np.median([x['true']['halves'][1] for x in R[m]]):.1f} mm, 1 % too long {np.median([x['wrong']['halves'][1] for x in R[m]]):.1f} mm | today's scale, middle {np.median(get(m, 'true', 'today_scale')):.3f}")
f1, f2 = get("One", "true", "focal_px"), get("Two", "true", "focal_px"); near = int(np.sum(abs(f2) < abs(f1))); q = rms(f2) / rms(f1); p = rms(get("Two", "true", "place_focal_mm")) / rms(get("One", "true", "place_focal_mm")); k1, k2 = int(get("One", "true", "ok").sum()), int(get("Two", "true", "ok").sum())
control = all(abs(np.median(get(m, "true", "focal_px")) - np.median(get(m, "wrong", "focal_px"))) / 2400 <= .001 for m in M); c = [near >= 15, q <= .7, p <= 1.05, k2 >= k1]
if rms(f1) < 4: print("SAID FIRST: with one distance the focal length is already found to better than 4 px (RMS); there is little to gain")
print(f"1. nearer to the truth with Two in {near} of 20 (15 asked): {c[0]}\n2. RMS {q:.2f} times One's (0.7 asked): {c[1]}\n3. place with the focal length found {p:.2f} times One's (1.05 asked): {c[2]}\n4. checks met {k2} against {k1}: {c[3]}")
print("->", "nothing is decided: the control failed" if not control else "TWO DISTANCES ARE BETTER" if all(c) else "not shown to be better: the guide stays with one distance" if not (c[0] and c[1]) else "better in the focal length, but 3 or 4 missed: no change of the guide")
