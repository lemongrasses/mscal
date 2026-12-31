"""Research only (docs/evidence/kalibr_camera_imu_rule.md): one short recording with Kalibr's lens and Kalibr's camera-to-IMU beside it. 640 x 480, so the limits in px of kalibr.py are halved.
usage: kalibr_imu.py test <camchain-imucam.yaml> <camchain.yaml>                       the measures on known shifts
       kalibr_imu.py lens <camchain.yaml> <run of step 1> <dump> <results-cam.txt>       (OWN_CALIB set, BLOCK=2)
       kalibr_imu.py imu <camchain-imucam.yaml> <run of step 2> ...    the first one decides
       kalibr_imu.py shift <camchain-imucam.yaml> <dump>               looked at afterwards, not in the rule: at which time offset the pictures' turning fits the gyro best, whole and in pieces"""
import os, re, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from kalibr import *
HALF = ((.2, .4), (.1, .2), (1.5, 3), (1.5, 3), (.25, .5)); ROT, ARM, TIME = (.3, .6), (10, 20), (1, 3)  # agrees within, differs from: degrees, mm, ms

def kalibr_imu(f): s = open(f).read(); n = [float(x) for l in re.findall(r"^  - \[(.*?)\]", s, re.M) for x in l.split(",")]; return np.array(n).reshape(4, 4), float(re.search(r"timeshift_cam_imu: (\S+)", s).group(1))
def say(d, e, L): return "DIFFERS" if abs(d) >= L[1] and abs(d) > 2 * e else "agrees" if abs(d) <= L[0] and e <= L[0] else "OPEN"
def compare(T, dt, R, t, shift, e):  # the arm is the camera's place seen from the IMU, in the IMU's axes, as one would measure it; e: errors of the difference (deg, mm, ms)
    a = np.degrees(np.linalg.norm(Rot.from_matrix(R @ T[:3, :3].T).as_rotvec())); p, q = -T[:3, :3].T @ T[:3, 3] * 1e3, -R.T @ t * 1e3; d = np.linalg.norm(p - q), (shift - dt) * 1e3; V = [say(a, e[0], ROT), say(d[0], e[1], ARM), say(d[1], e[2], TIME)]
    return f"turn {a:.3f} +- {e[0]:.3f} deg {V[0]}; arm {q.round(1)} against {p.round(1)} mm, {d[0]:.1f} +- {e[1]:.1f} mm {V[1]}; time {shift * 1e3:+.2f} against {dt * 1e3:+.2f} ms, {d[1]:+.2f} +- {e[2]:.2f} ms {V[2]} => {'DIFFERS' if 'DIFFERS' in V else 'OPEN' if 'OPEN' in V else 'AGREES'}"

if __name__ == "__main__" and sys.argv[1] == "test":
    print("lens", SAY(kalibr_file(sys.argv[3]))); T, dt = kalibr_imu(sys.argv[2]); print("arm and shift", T[:3, 3], dt); assert abs(np.linalg.det(T[:3, :3]) - 1) < 1e-6; R, t = T[:3, :3], T[:3, 3]
    for n, w, m, s in (("itself", 0, 0, 0), ("1 degree", 1, 0, 0), ("camera moved 15 mm along the IMU's x", 0, .015, 0), ("camera moved 25 mm", 0, .025, 0), ("5 ms later", 0, 0, .005)): R2 = Rot.from_rotvec(np.radians([0, w, 0])).as_matrix() @ R; print(n, "|", compare(T, dt, R2, -R2 @ (-R.T @ t + [m, 0, 0]), dt + s, (0, 0, 0)))
elif __name__ == "__main__" and sys.argv[1] == "shift":
    from scipy.interpolate import CubicSpline
    T, dt = kalibr_imu(sys.argv[2]); r = Rec(sys.argv[3]); G = CubicSpline(r.imu[:, 0], np.cumsum(np.r_[np.zeros((1, 3)), (r.imu[1:, 1:4] + r.imu[:-1, 1:4]) / 2 * np.diff(r.imu[:, 0])[:, None]], 0))  # gyro angle, small turns over the span
    S = np.arange(-30, 30.01, .25) * 1e-3
    def look(m, sel=slice(None), R=None, made=None):  # m pictures apart. -> best offset, misfit there, at Kalibr's offset and at 0, in rad/s
        k = np.arange(len(r.t) - m); k = k[np.isclose(r.t[k + m] - r.t[k], m * r.dt, rtol=.05)]; k = k[(r.t[k] > r.imu[0, 0] + .05) & (r.t[k + m] < r.imu[-1, 0] - .05)][sel]; w = (r.t[k + m] - r.t[k])[:, None]; g = lambda s: (G(r.t[k + m] + s) - G(r.t[k] + s)) / w
        c = Rot.from_matrix(r.R[k] @ r.R[k + m].transpose(0, 2, 1)).as_rotvec() / w if made is None else g(made) @ T[:3, :3].T + np.random.default_rng(1).normal(0, .03, (len(k), 3))  # turning of the camera, in its own axes
        def fit(s, full=False):
            q = g(s); a, b = c - c.mean(0), q - q.mean(0); U = R
            if U is None: u, _, v = np.linalg.svd(a.T @ b); U = u @ np.diag([1, 1, np.linalg.det(u @ v)]) @ v
            return (U, np.sqrt(((a - b @ U.T)**2).sum(1).mean())) if full else np.sqrt(((a - b @ U.T)**2).sum(1).mean())
        e = np.array([fit(s) for s in S]); i = e.argmin(); i = min(max(i, 1), len(S) - 2); y = e[i - 1:i + 2]; s = S[i] + .5 * (y[0] - y[2]) / (y[0] - 2 * y[1] + y[2]) * (S[1] - S[0]); return s * 1e3, fit(s), fit(dt), fit(0.), fit(s, True)[0], len(k)
    for m in (1, 3, 6): b = look(m); q = look(m, made=dt); print(f"{m} pictures apart ({b[5]}): best {b[0]:+.2f} ms, misfit {b[1]:.4f} rad/s, at Kalibr's {dt * 1e3:+.2f} ms {b[2]:.4f}, at 0 {b[3]:.4f}; turned from Kalibr's {np.degrees(np.linalg.norm(Rot.from_matrix(b[4] @ T[:3, :3].T).as_rotvec())):.2f} deg | with Kalibr's turn held: best {look(m, R=T[:3, :3])[0]:+.2f} ms | made up with Kalibr's offset: {q[0]:+.2f} ms")
    n = 4; b = look(3); print(f"in {n} pieces, the turn held as found:", [f"{look(3, slice(i * b[5] // n, (i + 1) * b[5] // n), b[4])[0]:+.2f}" for i in range(n)], "ms; Kalibr's turn held:", [f"{look(3, slice(i * b[5] // n, (i + 1) * b[5] // n), T[:3, :3])[0]:+.2f}" for i in range(n)], "ms")
elif __name__ == "__main__" and sys.argv[1] == "lens":
    K = kalibr_file(sys.argv[2]); p = of_run(sys.argv[3]); q = solve(p, F4, size=1e9, most=80, block=BLOCK); assert np.abs(q[0].cam[:4] - p.cam[:4]).max() < .1, "the run is not read right"; assert not Rec(sys.argv[4]).half; d = enough(Rec(sys.argv[4])); px = d.px[::100]
    a, ea, out = lens_of_all(d); w = lens_of_all(d, F5)[0].cam; print("Kalibr  ", SAY(K)); print(f"program, {len(p.n)} pictures ", SAY(p.cam), "+-", errors(q[2]).round(2)); print(f"research, {len(d.n)} pictures, {out} left out ", SAY(a.cam), "+-", ea.round(2)); print("research, nothing left out ", SAY(lens_of_all(d, leave=False)[0].cam)); print("research, k3 free ", SAY(w))
    print("left over on all pictures, poses solved again, median / all corners: Kalibr", on(d, K), "program", on(d, p.cam), "research", on(d, a.cam)); e, lo, hi = choices(d); print(f"20 choices of 50 pictures: spread focal length {e[0]:.2f} px ({lo[0]:.1f} to {hi[0]:.1f}), fx/fy {100 * e[1]:.3f} %, middle {e[2]:.2f}, {e[3]:.2f} px")
    s = open(sys.argv[5]).read(); v = np.array([float(x) for x in re.search(r"projection: \[(.*?)\] \+- \[(.*?)\]", s).group(2).split()]); eK = np.r_[v[:2].mean(), 0, v[2:4]]; print("Kalibr's own +-", v, "; the program is", ((NUM(p.cam) - NUM(K))[[0, 2, 3]] / eK[[0, 2, 3]]).round(2), "times that away (mean focal length, middle x, y)")  # fx and fy move together: the mean has the error of one
    judge(K, p.cam, px, np.hypot(e, eK), "Kalibr -> program (DECIDES)", HALF); judge(K, a.cam, px, np.hypot(e, eK), "Kalibr -> research", HALF); judge(a.cam, p.cam, px, e, "research -> program", HALF); judge(a.cam, w, px, e * 0, "research without -> with k3 (shown)", HALF)
elif __name__ == "__main__":
    T, dt = kalibr_imu(sys.argv[2]); E = []
    for f in sys.argv[3:]:  # the error: the largest of all runs, since halves can be alike by luck
        j = json.load(open(f"{f}/run.json")); d = j["diagnostics"]; g = d.get("segments")
        if j["result"] and g: own = [3 * x for x in d["gyro_attitude"]["stated_translation_std_m"]] if "gyro_attitude" in d else [d["accel"]["translation_std_m"]]; E.append([g["rotation_diff_deg"] / 2, max(g["translation_diff_m"] / 2, *own) * 1e3, g["timeshift_diff_ms"] / 2])
    print("half distances of the halves (arm: at least the program's own figure), deg mm ms:\n", np.round(E, 3)); e = np.max(E, 0) * 2**.5
    for f in sys.argv[3:]:
        j = json.load(open(f"{f}/run.json")); r, d = j["result"], j["diagnostics"]; print(f"\n{j['algorithm_id']} {j['algorithm_version']}, lens from {[i.get('source') for i in j['inputs']]}: {j['status']}")
        if not r: print("  no result:", j.get("message")); continue
        g = d["segments"]
        print("  " + compare(T, dt, np.array(r["T_cam_imu"]["rotation"]), np.array(r["T_cam_imu"]["translation"]), r["timeshift_cam_imu_s"], e)); print("  halves apart", {k: v for k, v in g.items()}, "\n  accel", d.get("accel"), "\n  correlation", d.get("correlation_peak"), "residual rad/s", d.get("residual_rms_rad_s"), "turning rad/s", d.get("excitation_rad_s"))
