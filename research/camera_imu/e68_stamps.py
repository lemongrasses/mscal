"""Missing pictures and the clocks of a recording, from its small files only (no picture is opened). docs/evidence/rig_recordings_20261224.md, part A.
usage: e68_stamps.py <recording folder>..."""
import json, os, sys
import numpy as np
def stamps(path): return np.array([[int(x) if x else -1 for x in l.split(",")[:3]] for l in open(path) if l[0].isdigit()], dtype=np.int64)  # written, device, host arrival
def imu(path): return np.array([[float(x) for x in l.split(",")[:7]] for l in open(path) if l[0].isdigit()])
def drift(d, h):  # arrival minus device stamp, ms: its floor in 10 s pieces (the least delayed arrival), a jump or a slope is a clock's
    o = (h - h[0] - (d - d[0])) / 1e6; k = ((h - h[0]) // 10_000_000_000).astype(int); return np.array([np.percentile(o[k == j], 2) for j in np.unique(k) if (k == j).sum() >= 20])
def look(rec):
    print("==", os.path.basename(rec.rstrip("/"))); c = stamps(f"{rec}/mav0/cam0/device_stamps.csv"); cap = json.load(open(rec + "/capture.json")) if os.path.exists(rec + "/capture.json") else {}
    folder = f"{rec}/mav0/cam0/data"; there = len(os.listdir(folder)) if os.path.isdir(folder) else 0
    print(f"  pictures: rows {len(c)}, files {there}, capture.json", {s["name"]: (s["received"], s["written"], s["dropped_queue"], s["lost_transport"]) for s in cap.get("streams", [])}, "(received, written, dropped in the queue, lost on the way)", cap.get("state", ""))
    d, h = c[:, 1], c[:, 2]; step = np.median(np.diff(d)); n = np.rint(np.diff(d) / step).astype(int) - 1; g = np.flatnonzero(n > 0); total = int(n.sum()); full = len(d) + total
    print(f"  one picture every {step / 1e6:.2f} ms, {(d[-1] - d[0]) / 1e9:.1f} s; missing {total} of {full} ({total / full:.1%}) at {len(g)} places; how many at a time:", {int(k): int((n[g] == k).sum()) for k in np.unique(n[g])})
    k = ((d[:-1] - d[0]) // 10_000_000_000).astype(int); per = np.array([n[k == j].sum() for j in range(k.max() + 1)]); print("  missing in each 10 s:", per.tolist())
    p = total / full; chance = np.array([((np.diff(np.flatnonzero(np.r_[True, np.random.default_rng(s).random(full - 2) >= p, True])) - 1) > 0).sum() for s in range(200)])
    print(f"  if every picture were lost by chance alone: {chance.mean():.0f} places expected ({np.percentile(chance, 1):.0f} to {np.percentile(chance, 99):.0f}), there are {len(g)}")
    print(f"  arrival against the camera's stamps, floor in 10 s pieces, ms: {np.round(drift(d, h), 1).tolist()}")
    f = f"{rec}/mav0/imu0/device_stamps.csv"
    if not os.path.exists(f): return
    q = stamps(f); m = imu(f"{rec}/mav0/imu0/data.csv"); qd, qh = q[:, 1], q[:, 2]; runs = qd[-1] != qd[0]
    print(f"  IMU: {len(q)} samples, its stamps {'run' if runs else 'STAND STILL'}")
    if runs:
        s = np.median(np.diff(qd)); j = np.rint(np.diff(qd) / s).astype(int) - 1; print(f"  one every {s / 1e6:.3f} ms; missing {j[j > 0].sum()} at {(j > 0).sum()} places, longest {j.max()}, backwards or equal {(np.diff(qd) <= 0).sum()}; arrival against its stamps, floor, ms: {np.round(drift(qd, qh), 1).tolist()}")
        tg, base = qd, d
    else: tg, base = qh, h
    w = np.linalg.norm(m[:, 1:4] - np.median(m[:, 1:4], 0), axis=1); at = lambda t: np.interp(t, (tg - tg[0]) / 1e9, w); T = (base - tg[0]) / 1e9; mid = at(.5 * (T[:-1] + T[1:]))
    if len(g): r = [mid[np.random.default_rng(s).choice(len(mid), len(g), False)].mean() for s in range(1000)]; print(f"  turning speed at the losses {mid[g].mean():.2f} rad/s, elsewhere {mid[n == 0].mean():.2f} (as many places by chance: {np.percentile(r, 1):.2f} to {np.percentile(r, 99):.2f})")
    print(f"  turning speed: middle {np.median(w):.2f}, 95 % below {np.percentile(w, 95):.2f} rad/s; in each 10 s (middle):", np.round([np.median(w[(tg - tg[0]) // 10_000_000_000 == j]) for j in range(int((tg[-1] - tg[0]) // 10_000_000_000) + 1)], 2).tolist())
    order = np.argsort(np.r_[h, qh]); print(f"  longest silence in arrival: pictures {np.diff(h).max() / 1e6:.0f} ms, IMU {np.diff(qh).max() / 1e6:.0f} ms")
    if runs and total:  # do the IMU's arrivals stall where pictures are lost?
        gap = np.diff(qh) / 1e6; x = np.searchsorted(qh, h[g]); near = [gap[max(0, i - 2):i + int(3 * (n[a] + 1)) + 5].max() for i, a in zip(x, g) if i < len(gap)]; rng = np.random.default_rng(0); y = np.searchsorted(qh, h[rng.choice(len(h) - 1, 300)]); far = [gap[max(0, i - 2):i + 8].max() for i in y if i < len(gap)]
        print(f"  longest IMU arrival gap near a loss: middle {np.median(near):.1f} ms, near any picture {np.median(far):.1f} ms")
for r in sys.argv[1:]: look(r)
