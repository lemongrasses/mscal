#!/usr/bin/env python3
"""The accelerometer's scale from a recording of the rig lying still on its six sides (docs/evidence/camera_imu_methods.md).
usage: python3 six_sides.py RECORDING [--g 9.789]
RECORDING: the folder of a step 2 recording (or one above it). Only mav0/imu0/data.csv is read; nothing is written. Needs numpy only.
--g: local gravity. The default holds for Taiwan near sea level within 0.02 %.
Ends with 0 when the answer can be used, 1 when the recording has to be made again, 2 when the call is wrong."""
import argparse, glob, os, sys
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument("recording"); ap.add_argument("--g", type=float, default=9.789); o = ap.parse_args()
found = sorted(glob.glob(os.path.join(glob.escape(o.recording), "**", "imu0", "data.csv"), recursive=True))
if len(found) != 1: print(f"{len(found)} IMU files found in {o.recording}; name the folder of one recording" + "".join("\n  " + f for f in found)); sys.exit(2)
m = np.loadtxt(found[0], delimiter=",", comments="#", ndmin=2); m = m[np.isfinite(m).all(1)]
if len(m) < 1000: print("too little IMU data"); sys.exit(1)
t = (m[:, 0] - m[0, 0]) * 1e-9; w, a = m[:, 1:4], m[:, 4:7]; NAME = ["+x", "-x", "+y", "-y", "+z", "-z"]
# Still: half seconds in which neither gyro nor accelerometer moves; joined while the direction stays the same.
k = np.floor(t / .5).astype(int); holds = []; cur = None
for j in range(k[-1] + 1):
    i = np.where(k == j)[0]; ok = len(i) >= 10 and np.linalg.norm(w[i].std(0)) < .01 and np.linalg.norm(a[i].std(0)) < .08 and np.linalg.norm(w[i].mean(0)) < .05
    if ok and cur is not None and np.linalg.norm(a[i].mean(0) - a[cur[0]:cur[0] + 50].mean(0)) < .15: cur[1] = i[-1]
    else:
        if cur is not None: holds.append(cur)
        cur = [i[0], i[-1]] if ok else None
if cur is not None: holds.append(cur)
H = []
for i0, i1 in holds:
    d = t[i1] - t[i0]
    if d < 6: continue
    c = (t[i0] + t[i1]) / 2; h = min(5, d / 2 - 1); s = (t >= c - h) & (t <= c + h); v = a[s].mean(0); ax = int(np.argmax(np.abs(v)))
    H.append(dict(t=t[i0], d=d, a=v, side=2 * ax + (v[ax] < 0), lean=np.degrees(np.arccos(min(1, abs(v[ax]) / np.linalg.norm(v)))), move=np.linalg.norm(a[s & (t < c)].mean(0) - a[s & (t >= c)].mean(0))))
print("Lying still:"); [print(f"  from {h['t']:6.1f} s for {h['d']:5.1f} s   axis up {NAME[h['side']]}   leaning {h['lean']:4.1f} deg   |a| {np.linalg.norm(h['a']):.4f}   drift inside {h['move']*1000:.1f} mm/s2") for h in H]
bad = []; missing = [NAME[s] for s in range(6) if s not in {h["side"] for h in H}]
if missing: print("NOT USABLE: no side of 6 s or more with this axis up: " + ", ".join(missing)); sys.exit(1)
if max(h["lean"] for h in H) > 20: bad.append("one side leans by more than 20 deg")
def solve(A, g=o.g):  # scale and zero error of each axis from |(a - b) / s| = g
    x = np.r_[1, 1, 1, 0, 0, 0.0]
    for _ in range(30):
        u = (A - x[3:]) / x[:3]; n = np.linalg.norm(u, axis=1); J = np.c_[-u * u / x[:3], -u / x[:3]] / n[:, None]; dx = np.linalg.lstsq(J, g - n, rcond=None)[0]; x = x + dx
        if np.abs(dx).max() < 1e-12: break
    return x
A = np.array([h["a"] for h in H]); side = [h["side"] for h in H]; first = [side.index(s) for s in range(6)]; again = [i for i in range(len(H)) if i not in first]
x6 = solve(A[first]); off = [np.linalg.norm((A[i] - x6[3:]) / x6[:3]) - o.g for i in again]
if not again: bad.append("no side was repeated, so the drift is not known")
for i, e in zip(again, off): print(f"Repeated side {NAME[side[i]]}: its length is off by {e*1000:+.1f} mm/s2 (allowed 10)")
if any(abs(e) > .010 for e in off): bad.append("the repeated side does not agree")
x = solve(A); r = np.random.default_rng(0); D = max([.005] + [abs(e) for e in off])  # drift of each side, and axes off by 0.3 deg
S = np.array([solve(A @ (np.eye(3) + np.triu(r.normal(0, np.radians(.3), (3, 3)), 1)).T + r.normal(0, D, A.shape)) for _ in range(500)]).std(0)
for i, n in enumerate("xyz"): print(f"  {n}: scale {(x[i]-1)*100:+.3f} +-{S[i]*100:.3f} %   zero error {x[3+i]:+.4f} +-{S[3+i]:.4f} m/s2")
print(f"Zero error of the gyro, mean of all sides: {np.mean([w[(t >= h['t'] + 1) & (t <= h['t'] + h['d'] - 1)].mean(0) for h in H], 0).round(5)} rad/s")
if S[0] > .003: bad.append("the scale of x is not known to 0.3 %")
if bad: print("NOT USABLE: " + "; ".join(bad)); sys.exit(1)
e = (1 / x[0] - 1) * 100
print(f"USABLE. By itself this scale of x would look like a focal length {e:+.2f} +-{S[0]*100:.2f} % too long. What is seen on the rig is about +1.2 (rig 3).")
