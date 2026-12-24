"""Trial only (ADR-0010, stage C): step 2 of RINGS.md, the 68 fits of run c with the corrected reader and version 2 of the picture points.  python3 rings_kitti.py EXTRACTED OUT.jsonl [--part I N]"""
import cv2

import kitti
import nid
import surface_kitti
import surface_rings as sr
from second_look import Corrected

if __name__ == "__main__":
    cv2.setNumThreads(1)
    kitti.Drive = Corrected; nid.Frame = sr.RingFrame; sr.use(2)
    surface_kitti.main()
