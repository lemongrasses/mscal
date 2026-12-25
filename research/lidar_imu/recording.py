"""Trial only (KI-52): simulated recordings for the LiDAR + IMU step, with a known answer, and the program run on them. Synthetic evidence.

A rig is turned by hand in a room. Its path is that of the camera on it, as docs/guide/collect.md describes the turning; the camera itself takes no
part. The LiDAR's scans come from scans.cpp, every point at its own time. World: x right, y down, z the way the rig looks.
p_cam = R_CI p_imu + T_CI = R_CL p_lidar + T_CL; p_imu = R_IL p_lidar + T_IL. Time: t_imu = t_lidar + SHIFT.
"""
import json
import os
import pathlib
import subprocess

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation as Rot

BIN = pathlib.Path(os.environ.get("KI52_BIN", pathlib.Path(__file__).resolve().parent / "bin"))  # holds scans (of scans.cpp) and mscal
_U, _, _Vt = np.linalg.svd(np.array([[.0106, .9998, -.0184], [.0117, .0183, .9998], [.9999, -.0108, -.0115]])); R_CI = _U @ _Vt
C_IN_I = np.array([.07, .05, -.03]); T_CI = -R_CI @ C_IN_I  # the camera's place in the IMU's axes, about as on the rig
R_CL = Rot.from_rotvec([.02, -.03, .01]).as_matrix() @ np.array([[.0, -1, 0], [0, 0, -1], [1, 0, 0]]); T_CL = np.array([.06, -.08, -.27])
R_IL, T_IL = R_CI.T @ R_CL, R_CI.T @ (T_CL - T_CI)
SHIFT, G, STEP = .012, 9.79, .002
LINES = {"OS1-32": 32, "OS1-64": 64, "OS1-128": 128}
ORIGIN = 1600000000_000000000


def smooth(g, n, tau):
    x = gaussian_filter1d(g.standard_normal(n), tau / STEP, mode="wrap"); return x / x.std()


def step2(seed, seconds, push=.20, side=0.0):
    """Step 2 as the guide has it: circle 10 s, tilt 7 s with the push, the circle turned round each time. The point the circling turns about lies 0.27 m in
    front of the camera, so 0.54 m from the LiDAR. Returns t, R (camera to world), p."""
    g = np.random.default_rng([seed, 1]); n = int((seconds + 4) / STEP); t = np.arange(n) * STEP; sp = 1 + .25 * smooth(g, n, .5)
    env = {k: np.zeros(n) for k in ("circle", "back", "tilt")}; i = j = 0
    while i < n:
        k, s = (("circle", 10), ("tilt", 7), ("back", 10), ("tilt", 7))[j % 4]; env[k][i:i + int(s / STEP)] = 1; i += int(s / STEP); j += 1
    env = {k: gaussian_filter1d(v, .3 / STEP) for k, v in env.items()}; A, B, w, h = *np.radians([6.5, 15, 35]), np.radians(.8); c = np.cumsum(sp * w / A) * STEP
    sway = [h * smooth(g, n, .25) for _ in range(3)]
    pan = A * np.cos(c) * (env["circle"] + env["back"]) + sway[0]; nod = A * np.sin(c) * (env["circle"] - env["back"]) + sway[1]
    roll = B * env["tilt"] * np.sin(np.cumsum(sp * w / B) * STEP) + sway[2]
    M = Rot.from_euler("YXZ", np.stack([pan, nod, roll], 1)).as_matrix(); f = M[:, :, 2]; p = np.zeros((n, 3))
    p[:, :2] = -.03 * f[:, :2] / np.sin(A) + .02 * np.stack([smooth(g, n, 1.) for _ in range(2)], 1)
    beat = lambda hz: np.sin(2 * np.pi * np.cumsum(hz * (1 + .2 * smooth(g, n, 1.))) * STEP)
    p[:, 2] = .02 * smooth(g, n, 1.) + env["tilt"] * push * beat(.45); p[:, 0] += env["tilt"] * side * beat(.37)
    return t, M, p


def step3(seed, seconds, half_deg=22, swing_s=1.5, behind=.75, stray=.05):
    """Step 3 as the guide has it: back and forth about each axis in turn, starting and stopping. One axis after the other: to one end, three times across,
    back to the middle; across takes about swing_s; a rest of 0.1 to 0.4 s at every end. The rig turns about the operator, behind the camera, so 0.48 m
    from the LiDAR, and that point strays; the tilt sideways about the way the camera looks."""
    g = np.random.default_rng([seed, 1]); n = int((seconds + 4) / STEP); t = np.arange(n) * STEP; a = np.zeros((n, 3)); i = j = 0
    while i < n:
        here = 0.0
        for way in (1, -1, 1, -1, 0):
            goal = way * half_deg * g.uniform(.8, 1.2); k = int(swing_s * np.sqrt(abs(goal - here) / (2 * half_deg)) * g.uniform(.8, 1.2) / STEP); u = np.arange(k) / k
            part = np.r_[here + (goal - here) * u ** 3 * (10 - 15 * u + 6 * u * u), np.full(int(g.uniform(.1, .4) / STEP), goal)][:n - i]
            a[i:i + len(part), j % 3] = part; i += len(part); here = goal
        j += 1
    a = np.radians(a) + np.radians(.8) * np.stack([smooth(g, n, .25) for _ in range(3)], 1)  # the hand's own unrest, as in step2
    M = Rot.from_euler("YXZ", a).as_matrix()
    return t, M, behind * (M[:, :, 2] - [0, 0, 1]) + stray * np.stack([smooth(g, n, 1.) for _ in range(3)], 1)


MOTIONS = {"step2": (step2, 120), "step3": (step3, 60)}


def room(seed):
    """Rectangles: centre, R (columns: the two directions in the plane, the normal), half sizes. The board's plate is the first one, the operator the second."""
    g = np.random.default_rng([seed, 2]); E = np.eye(3); out = []
    def add(c, R, hu, hv): out.append(np.r_[c, np.asarray(R).ravel(), hu, hv])
    def box(c, half, yaw):
        R = Rot.from_euler("y", yaw).as_matrix()
        for a in range(3):
            q = np.roll(E, -a - 1, axis=1)[:, [0, 1, 2]]  # the normal is axis a, the other two span the side
            for s in (-1, 1): add(c + R @ (s * half[a] * E[a]), R @ q, half[(a + 1) % 3], half[(a + 2) % 3])
    add([0, 0, 2.5], E, .30, .30); add([0, .4, -.75], E, .25, .9)
    floor, top = g.uniform(1.1, 1.5), g.uniform(1.3, 1.9); x0, x1, z0, z1 = -g.uniform(2.2, 5), g.uniform(2.2, 5), -g.uniform(2.5, 6), g.uniform(3.2, 5.5)
    yaw = Rot.from_euler("y", g.uniform(-3, 3, 4), degrees=True).as_matrix(); level = Rot.from_euler("x", 90, degrees=True).as_matrix(); across = Rot.from_euler("y", 90, degrees=True).as_matrix()
    add([0, floor, 0], level, 9, 9); add([0, -top, 0], level, 9, 9)
    for c, R in (([x0, 0, 0], yaw[0] @ across), ([x1, 0, 0], yaw[1] @ across), ([0, 0, z0], yaw[2]), ([0, 0, z1], yaw[3])): add(c, R, 9, 4)
    k = 0
    while k < 10:  # furniture, not between the rig and the board and not closer than 1.2 m
        half = g.uniform([.15, .2, .15], [.6, 1., .5]); c = np.array([g.uniform(x0 + .3, x1 - .3), 0, g.uniform(z0 + .3, z1 - .3)]); c[1] = floor - half[1]
        r = np.hypot(half[0], half[2])
        if np.hypot(c[0], c[2]) < 1.2 + r or (abs(c[0]) < .5 + r and 0 < c[2] < 2.6 + r): continue
        box(c, half, g.uniform(-np.pi, np.pi)); k += 1
    return np.array(out)


def imu(seed, seconds, t, M, p):
    """Rows of time, turning rate, specific force, 100 Hz, from 1 s on."""
    g = np.random.default_rng([seed, 3]); Mi = M @ R_CI; acc = np.gradient(np.gradient(p + M @ T_CI, STEP, axis=0), STEP, axis=0)
    om = np.zeros_like(p); om[1:-1] = (Rot.from_matrix(Mi[:-2]).inv() * Rot.from_matrix(Mi[2:])).as_rotvec() / (2 * STEP)
    s = np.arange(round(1 / STEP), round((seconds + 3) / STEP), round(.01 / STEP)); gy = om[s] + .001 * g.standard_normal((len(s), 3)) + [.001, -.001, .001]
    return np.c_[t[s], gy, np.einsum("nji,nj->ni", Mi[s], acc[s] - [0, G, 0]) + .01 * g.standard_normal((len(s), 3)) + [.02, -.01, .02]]


def write(folder, motion, lidar, seed, seconds=None, noise=.02, sweep=.1, period=.1):
    """One recording in the layout that the program reads. Returns the path (t, R, p of the camera) and the IMU's rows."""
    make, usual = MOTIONS[motion]; seconds = seconds or usual; folder = pathlib.Path(folder); (folder / "mav0" / "imu0").mkdir(parents=True)
    t, M, p = make(seed, seconds); m = imu(seed, seconds, t, M, p)
    np.c_[t, (M @ R_CL).reshape(-1, 9), p + M @ T_CL].tofile(folder / "poses.bin"); room(seed).tofile(folder / "rects.bin")
    subprocess.run([BIN / "scans", folder / "poses.bin", folder / "rects.bin", folder, *map(str, (LINES[lidar], 1024, 45, round(seconds / period), 1.2 - SHIFT, SHIFT, noise, 0.0, 1.0, 1000 * seed + LINES[lidar], sweep, period))], check=True)
    with open(folder / "mav0" / "imu0" / "data.csv", "w") as f:
        f.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")
        for r in m: f.write(f"{ORIGIN + round(r[0] * 1e9)}," + ",".join(f"{x:.10g}" for x in r[1:]) + "\n")
    return (t, M, p), m


def off_the_walls(folder, path, every=97):
    """A check of the simulator itself, by other code than scans.cpp: the points of one scan, each put into the room with the true pose of its own time, and
    their distance from the nearest surface [m]: rms and largest. It has to be the range noise or less (it is less where a wall is seen at an angle)."""
    folder = pathlib.Path(folder); t, M, p = path; Q = np.fromfile(folder / "rects.bin").reshape(-1, 14); f = sorted((folder / "mav0" / "lidar0" / "data").glob("*.xyzit")); f = f[min(every, len(f) - 1)]
    q = np.fromfile(f, np.float32).reshape(-1, 5).astype(float); at = (int(f.stem) - ORIGIN) * 1e-9 + SHIFT + q[:, 4]; k = np.clip(((at - t[0]) / STEP).astype(int), 0, len(t) - 2); u = ((at - t[k]) / STEP)[:, None]
    X = p + M @ T_CL; R = Rot.from_matrix(M @ R_CL); R = R[k] * Rot.from_rotvec((R[k].inv() * R[k + 1]).as_rotvec() * u); w = R.apply(q[:, :3]) + X[k] + u * (X[k + 1] - X[k]); best = np.full(len(w), 9.)
    for r in Q:
        A = r[3:12].reshape(3, 3); d = (w - r[:3]) @ A; ok = (abs(d[:, 0]) < r[12] + .05) & (abs(d[:, 1]) < r[13] + .05); best[ok] = np.minimum(best[ok], abs(d[ok, 2]))
    return float(np.sqrt((best ** 2).mean())), float(best.max())


def program(folder, work, mscal=None, sets=()):
    """The program itself on the command line, in a workspace of its own: import, run, check. Returns the run's and the validation's record."""
    work = pathlib.Path(work); say = lambda *a: subprocess.run([mscal or BIN / "mscal", *map(str, a)], capture_output=True, text=True)
    say("init", work, "--name", "trial"); say("-w", work, "sensor", "add", "os1", "--role", "lidar"); say("-w", work, "sensor", "add", "imu", "--role", "imu")
    d = say("-w", work, "dataset", "import", folder, "--reader", "euroc_asl", "--bind", "lidar0=os1", "--bind", "imu0=imu")
    k = say("-w", work, "task", "create", "--kind", "lidar_imu", "--sensor", "os1", "--sensor", "imu", "--dataset", d.stdout.split()[0], *(x for v in sets for x in ("--set", v)))
    r = say("-w", work, "run", k.stdout.split()[0]); say("-w", work, "validate", r.stdout.split()[1].rstrip(":"))
    (run,), (val,) = ([json.loads(f.read_text()) for f in work.glob(g)] for g in ("runs/*/run.json", "validations/*.json"))
    return run, val
