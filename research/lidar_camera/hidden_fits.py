"""Trial only (KI-45): the synthetic fits of rings_synth.py with the new test for hidden points, by HIDDEN.md, step 2.  python3 hidden_fits.py os1|refuse|old OUT.jsonl CACHE_FOLDER [--part I N]"""
import sys

import cv2

import hidden_rings as hr
import nid
import rings_synth as rs
import surface_rings as sr

hr.use("new"); sr.RingFrame = hr.Frame  # every frame of rings_synth.py is made through this name
EVERY = rs.run


def run(*job):
    for r in EVERY(*job):
        yield r
        if r["key"][3:] == [2, 0]:  # the runs with added motion error come after this one and are left out
            return


rs.run = run
if __name__ == "__main__":
    cv2.setNumThreads(1); assert nid.Frame is not hr.Frame
    rs.main()
