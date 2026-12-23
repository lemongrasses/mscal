"""Trial only (ADR-0010, stage C): KITTI raw `_extract` drives as frames for nid.py. Written from KITTI's readme and its files' own format notes.
KITTI is CC BY-NC-SA: read in place, nothing of it is stored here. Axes: camera x right, y down, z forward; LiDAR x forward, y left, z up."""
import pathlib
from datetime import datetime

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot


def _stamps(f):
    """Seconds, the nanoseconds kept."""
    out = []
    for l in f.read_text().split("\n"):
        if l.strip():
            out.append(datetime.fromisoformat(l[:19]).timestamp() + float("0" + l[19:].strip()))
    return np.array(out)


def _calib(f):
    out = {}
    for l in f.read_text().split("\n"):
        k, _, v = l.partition(":")
        try:
            out[k] = np.array([float(x) for x in v.split()])
        except ValueError:
            pass
    return out


class Drive:
    def __init__(self, folder):
        """folder: .../<day>/<day>_drive_NNNN_extract"""
        self.dir = pathlib.Path(folder); day = self.dir.parent
        c, v, i = (_calib(day / f"calib_{n}.txt") for n in ("cam_to_cam", "velo_to_cam", "imu_to_velo"))
        self.K = [c[f"K_0{k}"].reshape(3, 3) for k in (0, 1)]
        self.D = [c[f"D_0{k}"] for k in (0, 1)]
        R0, t0 = v["R"].reshape(3, 3), v["T"]
        R1, t1 = c["R_01"].reshape(3, 3), c["T_01"]
        self.reference = [(R0, t0), (R1 @ R0, R1 @ t0 + t1)]  # p_cam = R p_lidar + t, left and right grey camera, pictures not rectified
        self.stereo = (R1, t1)
        self.R_vi, self.t_vi = i["R"].reshape(3, 3), i["T"]
        velo = self.dir / "velodyne_points"
        self.begin, self.forward, self.end = (_stamps(velo / f"timestamps{s}.txt") for s in ("_start", "", "_end"))
        self.pictures = [_stamps(self.dir / f"image_0{k}/timestamps.txt") for k in (0, 1)]
        f = sorted((self.dir / "oxts/data").glob("*.txt")); self.oxts_t = _stamps(self.dir / "oxts/timestamps.txt")
        self.oxts = np.array([np.loadtxt(x)[[8, 9, 10, 17, 18, 19]] for x in f])  # vf vl vu, wx wy wz
        assert len(self.oxts) == len(self.oxts_t)

    def motion(self, t):
        """Turn rate and velocity of the LiDAR at time t, in LiDAR axes, from the car's GPS/IMU unit."""
        q = np.array([np.interp(t, self.oxts_t, c) for c in self.oxts.T])
        w = self.R_vi @ q[3:]
        return w, self.R_vi @ q[:3] - np.cross(w, self.t_vi)

    def scan(self, i, late=0.0, untwist=True):
        """x y z intensity laser of scan i, moved to the picture's moment.
        KITTI's readme: the cameras are triggered when the laser looks exactly forward, and it turns counter-clockwise. late: the picture is taken so many seconds after that moment."""
        P = np.loadtxt(self.dir / f"velodyne_points/data/{i:010d}.txt")
        az = np.arctan2(P[:, 1], P[:, 0])  # 0 = forward; the turn begins and ends at the rear
        laser = np.r_[0, np.cumsum(np.diff(az % (2 * np.pi)) < -np.pi)]  # the file holds one laser after the other
        if untwist:
            dt = az / (2 * np.pi) * (self.end[i] - self.begin[i]) - late  # when it was measured, from the picture's moment
            w, v = self.motion(self.forward[i])
            P[:, :3] = Rot.from_rotvec(dt[:, None] * w).apply(P[:, :3]) + dt[:, None] * v
        return np.column_stack([P, laser])

    def picture(self, i, cam, standing=False):
        """The picture triggered by scan i, without lens distortion, same K. Its stamp comes about 17 ms after the forward moment on the street drives.
        None if there is none within 40 ms of that. standing: nothing moves, so simply the nearest picture."""
        d = self.pictures[cam] - self.forward[i]; k = int(np.abs(d - .017).argmin())
        if abs(d[k] - .017) > .04 and not standing:
            return None
        img = cv2.imread(str(self.dir / f"image_0{cam}/data/{k:010d}.png"), cv2.IMREAD_GRAYSCALE)
        return cv2.undistort(img, self.K[cam], self.D[cam])

    def frames(self, cam, scans, standing=False, **scan):
        """(picture, cloud) of the given scans; those without a picture are left out."""
        return [(p, self.scan(i, **scan)) for i in scans if (p := self.picture(i, cam, standing)) is not None]
