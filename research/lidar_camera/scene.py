"""Trial only (ADR-0010, stage B): a synthetic scene for LiDAR + camera without a board, with a known answer.

Room, camera and mounting are those of tests/unit/lidar_camera_scene.hpp. Added: near and far things (2 to 40 m), texture, a relation of
LiDAR intensity to picture brightness that is NOT perfect, cast shadows, hidden points, a gain per laser.
Axes: camera x right, y down, z forward; LiDAR x forward, y left, z up. T_cam_lidar: p_cam = R p_lidar + t.
"""
from dataclasses import dataclass, field

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

K = np.array([[600.0, 0, 640], [0, 600.0, 360], [0, 0, 1]])
SIZE = (1280, 720)
R_TRUE = Rot.from_rotvec([0.02, -0.03, 0.01]).as_matrix() @ np.array([[0.0, -1, 0], [0, 0, -1], [1, 0, 0]])
T_TRUE = np.array([0.06, -0.08, -0.27])
SUN = np.array([0.45, -0.8, -0.4]) / np.linalg.norm([0.45, -0.8, -0.4])  # from a surface towards the light


@dataclass
class Rect:
    p: np.ndarray       # centre, world = camera frame of the first picture
    R: np.ndarray       # columns: the two directions in the plane, and the normal
    half: tuple         # half sizes [m]
    tex: int            # texture number
    grey: float         # mean reflectance
    contrast: float     # of the texture
    lidar_gain: float   # reflectance seen by the LiDAR / by the camera, differs per material


@dataclass
class Options:
    kind: str = "full"        # full | one_plane | one_depth | far | no_texture
    same: float = 0.7         # share of the texture that LiDAR and camera see alike; the rest is independent
    shadows: bool = True
    range_noise: float = 0.02
    laser_gain: float = 0.15  # spread of the gain from laser to laser
    grey_noise: float = 2.0
    rings: int = 64
    fov: float = 45.0         # vertical, degrees, half up and half down
    step: float = 360 / 1024  # between columns, degrees
    lifts: tuple = (0.0,)     # heights [m] at which a scan is taken for one cloud (LiDAR moved slowly up and down)


def _texture(rng, n=512):
    """Patches and soft spots, mean 0, about +-1; one pixel is 2 cm, repeated."""
    out = np.zeros((n, n))
    for cell, w in ((8, .3), (24, .5), (64, .6)):
        g = rng.uniform(-1, 1, (n // cell + 1, n // cell + 1))
        out += w * cv2.resize(g, (n, n), interpolation=cv2.INTER_NEAREST if cell > 8 else cv2.INTER_LINEAR)
    return out / np.abs(out).max()


@dataclass
class Scene:
    seed: int = 1
    opt: Options = field(default_factory=Options)

    def __post_init__(self):
        g = np.random.default_rng(self.seed)
        self.rng, self.rects = g, []
        k = self.opt.kind
        flat = np.eye(3)
        floor = Rot.from_euler("x", 90, degrees=True).as_matrix()

        def add(p, R, half):
            i = len(self.rects)
            c = 0.0 if k == "no_texture" else g.uniform(.25, .45)
            grey = 0.5 if k == "no_texture" else g.uniform(.3, .7)
            gain = 1.0 if k == "no_texture" else g.uniform(.6, 1.4)
            self.rects.append(Rect(np.array(p, float), R, half, i, grey, c, gain))

        if k == "one_plane":
            add([0, 0, 6], flat, (30, 20))
        elif k == "one_depth":  # things side by side, all at 6 m, in front of nothing
            for x in np.linspace(-5, 5, 6):
                for y in (-1.8, 0.2, 2.2):
                    add([x, y, 6 + g.uniform(-.05, .05)], flat, (.8, .8))
        elif k == "far":
            add([0, 0, 60], flat, (80, 40))
            for x in np.linspace(-25, 25, 8):
                a = g.uniform(-.5, .5)
                add([x, g.uniform(-4, 4), g.uniform(35, 50)], Rot.from_euler("y", a).as_matrix(), (2.5, 4))
        else:
            add([0, 1.6, 22], floor, (30, 21.5))
            add([0, -4, 40], flat, (45, 12))
            add([-9, -2, 18], Rot.from_euler("y", 75, degrees=True).as_matrix(), (12, 4))
            for z, n in ((2.5, 4), (4.5, 5), (8, 5), (15, 5), (25, 4)):
                for x in np.linspace(-.85, .85, n) * z:
                    e = g.uniform(-.6, .6, 3) * [.5, 1, .3]
                    h = g.uniform(.25, .4) * (z / 4 + .5)
                    add([x + g.uniform(-.2, .2), 1.6 - h - g.uniform(0, .25) * z, z + g.uniform(-.4, .4)], Rot.from_euler("xyz", e).as_matrix(), (h * .8, h))
        self.shared = [_texture(g) for _ in self.rects]
        self.own = [_texture(g) for _ in self.rects]  # seen by the LiDAR only
        self.lasers = 1 + self.opt.laser_gain * g.standard_normal(self.opt.rings)

    def cast(self, o, d):
        """Nearest hit of rays o + l d: distance (inf = none), rectangle, place in it."""
        best = np.full(len(d), np.inf); who = np.full(len(d), -1); uv = np.zeros((len(d), 2))
        o = np.broadcast_to(o, d.shape)
        for i, r in enumerate(self.rects):
            den = d @ r.R[:, 2]
            with np.errstate(divide="ignore", invalid="ignore"):
                l = ((r.p - o) @ r.R[:, 2]) / den
            ok = np.isfinite(l) & (l > 1e-6) & (l < best)
            j = np.flatnonzero(ok)
            q = (o[j] + l[j, None] * d[j] - r.p) @ r.R[:, :2]
            j2 = (np.abs(q[:, 0]) <= r.half[0]) & (np.abs(q[:, 1]) <= r.half[1])
            j, q = j[j2], q[j2]
            best[j], who[j], uv[j] = l[j], i, q
        return best, who, uv

    def _sample(self, maps, who, uv):
        out = np.zeros(len(who))
        for i in np.unique(who[who >= 0]):
            s = who == i
            a = (np.floor(uv[s] / .02).astype(int)) % 512
            out[s] = maps[i][a[:, 1], a[:, 0]]
        return out

    def picture(self, R_wc, p_wc, seed=0):
        """Grey picture from a camera at p_wc with axes R_wc in the world."""
        u, v = np.meshgrid(np.arange(SIZE[0]), np.arange(SIZE[1]))
        d = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(u.shape)], -1).reshape(-1, 3) @ R_wc.T
        l, who, uv = self.cast(p_wc, d)
        hit = who >= 0
        grey = np.array([r.grey for r in self.rects])[who]
        con = np.array([r.contrast for r in self.rects])[who]
        albedo = np.clip(grey * (1 + con * 2 * self._sample(self.shared, who, uv)), .02, 1)
        n = np.array([r.R[:, 2] for r in self.rects])[who]
        n = np.where(((n * d).sum(1) > 0)[:, None], -n, n)
        light = .45 + .55 * np.clip(n @ SUN, 0, 1)
        if self.opt.shadows:
            j = np.flatnonzero(hit & (n @ SUN > 0))
            ls, _, _ = self.cast(p_wc + l[j, None] * d[j] + 1e-3 * n[j], np.broadcast_to(SUN, (len(j), 3)))
            light[j[np.isfinite(ls)]] = .45
        img = np.where(hit, 255 * (albedo * light) ** (1 / 1.8), 235.0).reshape(SIZE[1], SIZE[0])
        img = cv2.GaussianBlur(img, (0, 0), .7) + np.random.default_rng([self.seed, seed, 1]).normal(0, self.opt.grey_noise, img.shape)
        return np.clip(img, 0, 255).astype(np.uint8)

    def cloud(self, R_wc, p_wc, seed=0):
        """x y z intensity laser in the LiDAR frame of the pose; rings as an Ouster has them, +-60 deg to the sides."""
        g = np.random.default_rng([self.seed, seed, 2])
        el, az = np.meshgrid(np.radians(np.linspace(.5, -.5, self.opt.rings) * self.opt.fov), np.radians(np.arange(-60, 60, self.opt.step)), indexing="ij")
        laser = np.repeat(np.arange(self.opt.rings), el.shape[1])
        dl = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1).reshape(-1, 3)
        out = []
        for lift in self.opt.lifts:
            ol = np.array([0, 0, lift])
            o = R_wc @ (R_TRUE @ ol + T_TRUE) + p_wc
            l, who, uv = self.cast(o, dl @ (R_wc @ R_TRUE).T)
            j = np.flatnonzero((who >= 0) & (l < 100)); w = who[j]
            grey, con, gain = (np.array([getattr(r, a) for r in self.rects])[w] for a in ("grey", "contrast", "lidar_gain"))
            tex = self.opt.same * self._sample(self.shared, w, uv[j]) + (1 - self.opt.same) * self._sample(self.own, w, uv[j])
            I = np.clip(grey * gain * (1 + con * 2 * tex) * self.lasers[laser[j]] + g.normal(0, .02, len(j)), 0, 1)
            rr = l[j] + g.normal(0, self.opt.range_noise, len(j))
            out.append(np.column_stack([ol + rr[:, None] * dl[j], I, laser[j]]))
        return np.vstack(out)

    def frames(self, n):
        """n standing places: (picture, cloud). The first is the world's origin."""
        g = np.random.default_rng([self.seed, 3]); out = []
        for i in range(n):
            R = Rot.from_euler("yxz", g.uniform(-1, 1, 3) * [12, 3, 3] * (i > 0), degrees=True).as_matrix()
            p = g.uniform(-1, 1, 3) * [.8, .2, .5] * (i > 0)
            out.append((self.picture(R, p, i), self.cloud(R, p, i)))
        return out
