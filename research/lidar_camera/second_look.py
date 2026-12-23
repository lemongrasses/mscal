"""Trial only (ADR-0010, stage C): runs b and c again with the reader corrected, by SECOND_LOOK.md.
  python3 second_look.py nid|points EXTRACTED OUT.jsonl [--part I N]"""
import sys

import cv2
from scipy.spatial.transform import Rotation as Rot

import kitti
import kitti_run
import surface_kitti


class Corrected(kitti.Drive):
    """KITTI's points are already corrected for the car's motion, so they are taken as they are. late: the picture is taken so many seconds after the forward moment."""
    def scan(self, i, late=0.0, untwist=False):
        P = super().scan(i, untwist=False)
        if late:
            w, v = self.motion(self.forward[i]); P[:, :3] = Rot.from_rotvec(-late * w).apply(P[:, :3]) - late * v
        return P


if __name__ == "__main__":
    cv2.setNumThreads(1)
    kitti.Drive = Corrected
    which = sys.argv.pop(1)
    if which == "nid":
        sys.argv.insert(1, "b"); kitti_run.main()
    else:
        surface_kitti.main()
