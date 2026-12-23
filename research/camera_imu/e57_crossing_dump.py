"""A stored recording again with crossings in place of the program's corners (docs/evidence/aprilgrid_corner_proposal.md). Information only.
usage: e57_crossing_dump.py <folder with links_<name>> <name> <new name>   (corners do not depend on the calibration; the poses use the dump's)"""
from e54_crossings import *
def job(a):
    p, name, K, D = a; q = one((p, name))[0]
    if len(q["ids"]) < 12: return None
    ok, rv, tv = cv2.solvePnP(q["X"], q["x"], K, D, p["rv"].copy(), p["tv"].copy(), True, cv2.SOLVEPNP_ITERATIVE); R = cv2.Rodrigues(rv)[0]
    e = q["x"] - cv2.projectPoints(q["X"], rv, tv, K, D)[0][:, 0]; return dict(t=p["t"], R_ct=R.tolist(), p_tc=(-R.T @ tv[:, 0]).tolist(), ids=[int(i) for i in q["ids"]], px=q["x"].tolist(), X=q["X"].tolist()), float(np.sqrt((e ** 2).sum(1).mean()))
if __name__ == "__main__":
    n, new = sys.argv[2:4]; d = load(n); k = d["camera"]["intrinsics"]; K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); D = np.array(d["camera"]["distortion"]["coefficients"], float); ft = np.array(d["frame_t"]); N = picture_names(n.rstrip("a")); J = []
    for p in d["poses"]: R = np.array(p["R_ct"]); J.append((dict(X=np.array(p["X"], float), x=np.array(p["px"], float), ids=np.array(p["ids"]), rv=cv2.Rodrigues(R)[0], tv=(-R @ np.array(p["p_tc"])).reshape(3, 1), t=p["t"]), N[int(np.argmin(abs(ft - p["t"])))], K, D))
    with ProcessPoolExecutor(8) as ex: r = list(ex.map(job, J, chunksize=16))
    keep = [x for x in r if x]; print(f"{n}: {len(keep)} of {len(J)} poses, corners kept {sum(len(x[0]['ids']) for x in keep) / sum(len(p['ids']) for p in d['poses']):.1%}, corner error, middle {np.median([x[1] for x in keep]):.2f} px"); save(dict(d, poses=[x[0] for x in keep]), new)
