"""Research only: helpers around joint_tool (one solve over several recordings, camera values free). docs/evidence/rig_recordings_20261224.md, joint solve."""
import hashlib, uuid
from lab import *
import gyroatt as ga
JT = os.path.join(B, "joint_tool"); KEEP = os.path.join(B, "out", "start74"); os.makedirs(KEEP, exist_ok=True)
def path(n): return os.path.join(B, "dump", n + ".json")
def start(n):  # today's method, then gyro attitude: rotation, place, shift, biases, gravity; kept, because it is the same every time
    f = os.path.join(KEEP, n + ".json")
    if os.path.exists(f) and os.path.getmtime(f) > os.path.getmtime(path(n)): return json.load(open(f))
    d = load(n); l = solve(n, threads=3)["linear"]; g = ga.run(ga.Data(d), l)
    s = dict(R_ci=g["R_ci"].tolist(), t_ci=g["t_ci"].tolist(), shift_s=float(g["shift_s"]), gyro_bias=g["fit"]["bias"].tolist(), accel_bias=g["accel_bias"].tolist(), g=g["g"].tolist(), camera=cam(d), span=span(d)); json.dump(s, open(f, "w")); return s
def cam(d): k = d["camera"]["intrinsics"]; return [k["fx"], k["fy"], k["cx"], k["cy"], *d["camera"]["distortion"]["coefficients"][:4]]
def rec(n, group="a", board="a", name=None, st=None, **kw): s = st or start(n); return dict(name=name or n, dump=path(n), group=group, board=board, start={k: s[k] for k in ("shift_s", "gyro_bias", "accel_bias", "g")}, **kw)
def spec(recs, groups, boards, ext, **kw): return dict(recordings=recs, groups=groups, boards=boards, extrinsic=dict(R_ci=ext["R_ci"], t_ci=ext["t_ci"]), **kw)
def run(s, threads=2):
    f = os.path.join(B, "out", f"tmp74_{uuid.uuid4().hex[:10]}.json"); json.dump(dict(s, threads=threads), open(f, "w"))
    try: r = subprocess.run([JT, f], capture_output=True, text=True); return json.loads(r.stdout) if r.returncode == 0 else dict(error=r.stderr.strip()[-300:])
    finally: os.unlink(f)
def words(r, ref=None):
    if "error" in r: return "ERROR " + r["error"]
    c = 10 * cam_in_imu(r); o = f"camera from the IMU {c.round(1).tolist()} mm" + (f", {np.linalg.norm(np.array(r['t_ci']) - ref[1]) * 1e3:.1f} mm and {ang(ref[0], r['R_ci']):.2f} deg from the reference" if ref else "") + f"; size {r['size']:.4f}; {r['seconds']:.0f} s, {r['iterations']} steps, shift settled {r['shift_settled']}"
    for n, q in r["cameras"].items(): k = q["camera"]; s = r.get("std", {}).get("camera " + n); o += f"\n    camera {n}: f {(k[0] + k[1]) / 2:.1f} (fx {k[0]:.1f} fy {k[1]:.1f}{f', formal {s[0]:.1f}' if s and len(s) == 8 else ''}) middle {k[2]:.1f} {k[3]:.1f} distortion {np.round(k[4:], 4).tolist()}"
    for n, q in r["boards"].items(): o += f"\n    board {n}: corners inwards {q[0]:.2f} px, bend {1e3 * q[1]:+.1f} {1e3 * q[2]:+.1f} mm"
    for n, q in r["recordings"].items(): o += f"\n    {n}: shift {1e3 * q['shift_s']:+.2f} ms, gravity {q['gravity']:.3f}, {q['pictures']} pictures, corners {q['middle_px']:.2f} px (rms {q['rms_px']:.2f}), gyro x{q['gyro_factor']:.2g} accelerometer x{q['accel_factor']:.2g}, last step {q['shift_steps_ms'][-1]:.4f} ms"
    return o
