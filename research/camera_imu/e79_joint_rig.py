"""The joint solve on the rig's recordings, by the rule in docs/evidence/rig_recordings_20261224.md. usage: e79_joint_rig.py alone | together | euroc [J2: biases that wander]   results: build/new_recordings/joint_<step>.json"""
import sys
from concurrent.futures import ThreadPoolExecutor
from e78_joint_sim import joint
from joint import *
CAD, TAPE = np.array([72.5, 60, -20]), np.array([70., 50, -30]); R0 = None
def line(k, r, ref=None):
    if "error" in r: return f"{k:44s} {r}"
    global R0; R0 = np.array(r["R_ci"]) if R0 is None else R0; c = np.array(r["cameras"]["a"]["camera"]); p = 10 * cam_in_imu(r); e = Rot.from_matrix(np.array([[0, 1., 0], [0, 0, 1], [1, 0, 0]]).T @ np.array(r["R_ci"])).as_rotvec(degrees=True)
    return f"{k:44s} focal {c[:2].mean():.1f} (fx {c[0]:.1f} fy {c[1]:.1f}) middle {c[2]:.1f} {c[3]:.1f} | place {p.round(1).tolist()} mm | rotation from parallel axes {e.round(2).tolist()} deg, {ang(R0, r['R_ci']):.2f} from the first line | shift {[round(1e3 * q['shift_s'], 2) for q in r['recordings'].values()]} ms | inwards {[round(q[0], 2) for q in r['boards'].values()]} px bend {[[round(1e3 * z, 1) for z in q[1:]] for q in r['boards'].values()]} | gravity {[round(q['gravity'], 3) for q in r['recordings'].values()]} size {r['size']:.4f} | corners {[round(q['middle_px'], 2) for q in r['recordings'].values()]} px, whitened {[round(q['imu_whitened'], 2) for q in r['recordings'].values()]} fg {[round(1e4 * q['gyro_factor'], 1) for q in r['recordings'].values()]}e-4 bias wanders {[np.round(q['accel_wander'], 3).max().item() for q in r['recordings'].values()]} m/s2 fa {[round(1e4 * q['accel_factor']) for q in r['recordings'].values()]}e-4 | {r['seconds']:.0f} s settled {r['shift_settled']}" + (f" | from the reference {ang(ref[0], r['R_ci']):.2f} deg {1e3 * np.linalg.norm(np.array(r['t_ci']) - ref[1]):.1f} mm" if ref else "")
if __name__ == "__main__":
    w = sys.argv[1]; kw = dict(wander_s=5.) if "J2" in sys.argv else {}; N = {"174713": "new2a", "203607": "r1_24", "204223": "r2_24"}; J = {}
    if w == "euroc": J = {"euroc, primary": joint(["euroc_ref"], outer=6, **kw), "euroc, bend free": joint(["euroc_ref"], bend=True, outer=6, **kw), "euroc, middle and distortion held": joint(["euroc_ref"], camhold=("centre", "distortion"), outer=6, **kw), "euroc, all held": joint(["euroc_ref"], camhold=("focal", "centre", "distortion"), outer=6, **kw), "euroc, primary, whole boards": joint(["euroc_ref"], least=144, outer=6, **kw)}
    if w == "alone": J = {f"{a} alone, start 2378/2410": joint([n], outer=6, **kw) for a, n in N.items()} | {"203607 alone, start 2424": joint(["r1_11"], outer=6, **kw), "204223 alone, start 2424": joint(["r2_11"], outer=6, **kw), "174713 alone, start 2424": joint(["new2"], outer=6, **kw)}
    if w == "together":
        A = list(N.values()); J = {"ALL THREE, primary": joint(A, outer=6, **kw)} | {f"without {a}": joint([m for m in A if m != n], outer=6, **kw) for a, n in N.items()} | {"start 2424": joint(["new2", "r1_11", "r2_11"], outer=6, **kw), "bend free": joint(A, bend=True, outer=6, **kw), "size free": joint(A, size=True, outer=6, **kw), "whole boards only": joint(A, least=144, outer=6, **kw), "96 corners and more": joint(A, least=96, outer=6, **kw)}
    with ThreadPoolExecutor(3) as ex: R = list(ex.map(run, J.values()))
    ref = reference("euroc") if w == "euroc" else None; [print(line(k, r, ref)) for k, r in zip(J, R)]; json.dump(dict(zip(J, R)), open(f"{W}/build/new_recordings/joint_{w}{'_J2' if kw else ''}.json", "w"))
