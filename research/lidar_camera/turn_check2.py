"""Trial only (ADR-0010): turn_check.py, version 2: only pairs whose camera turn has a calculated deviation under 0.025 deg are used; the rule is TURN_CHECK2.md. Same arguments as turn_check.py."""
import cv2
import numpy as np

import turn_check as tc

DEVIATION = .025  # deg, chosen after looking at seeds 21 to 40
EVERY, FIT = tc.camera_turn, tc.compare


def camera_turn(a, b, K):
    r = EVERY(a, b, K)
    return r if r is not None and r[1] < DEVIATION else None


def compare(turns):
    return FIT(turns) if len(turns) >= 3 else (np.eye(3), np.zeros(0), np.zeros(0))  # turn_judge.py says "not known" under 10 pairs


tc.camera_turn, tc.compare = camera_turn, compare
if __name__ == "__main__":
    cv2.setNumThreads(1)
    tc.main()
