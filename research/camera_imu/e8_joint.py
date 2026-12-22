"""Joint fit (vi_refine) on the rig's recordings, whole, saved; then compared with each other. usage: e8_joint.py run <name> | compare <names>"""
import sys
from lab import *
P = lambda n: os.path.join(B, "out", "joint_" + n + ".json")
if sys.argv[1] == "run":
    n = sys.argv[2]; json.dump(solve(n, refine=True, threads=3), open(P(n), "w"))
else:
    N = sys.argv[2:]; R = {n: json.load(open(P(n)))["refined"] for n in N}
    for i, a in enumerate(N):
        c = cam_in_imu(R[a]); print(a, "cam in IMU", c.round(2), "shift", round(R[a]["shift_s"] * 1e3, 2), "|g|", round(R[a]["gravity"], 3))
        for b in N[i + 1:]: q = diff(R[a], R[b]); print(f"joint {a} - {b}: {q[0]:.2f} deg {q[1]:.1f} mm")
