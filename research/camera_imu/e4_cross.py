"""Do recordings of the same rig agree with each other? (gyro attitude and linear; joint from the e1 logs)"""
import sys
from lab import *
import gyroatt as ga
names = sys.argv[1:]; W_, L_ = {}, {}
for n in names:
    D = ga.Data(load(n)); L_[n] = solve(n)["linear"]; W_[n] = ga.run(D, L_[n])
for tag, S in (("linear", L_), ("gyro att", W_)):
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            q = diff(S[a], S[b]); print(f"{tag:8s} {a} - {b}: {q[0]:.2f} deg {q[1]:.1f} mm; shift differs {q[2]:.1f} ms")
for n in names: print(n, "R_ci rotvec deg", np.degrees(Rot.from_matrix(W_[n]["R_ci"]).as_rotvec()).round(2), "cam in IMU", cam_in_imu(W_[n]).round(2), "g dir", (W_[n]["g"] / W_[n]["gravity"]).round(4))
