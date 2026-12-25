"""Trial 1's rule, part 1. usage: python3 -I trial1_verdict.py <research folder> <results folder>. Strong: lens share under 1 %."""
import sys,glob,json; sys.path.insert(0,sys.argv[1])
from trial1 import *
Q=[json.loads(l) for f in glob.glob(sys.argv[2]+"/*.txt") for l in open(f) if l.startswith("{")]; rms=lambda v: float(np.sqrt(np.mean(np.square(v))))
def err(q): L=places(q); return np.array([[np.linalg.norm(np.array(p)-q["true"]) for p in q["today"]],[np.linalg.norm(L[ALL,"honest",e]-q["true"]) for e in GIVEN]])
pub=lambda q:q["twin"].startswith(("tum","euroc")); G={"rig strong":[q for q in Q if not pub(q) and q["lens"]<.01],"rig weak":[q for q in Q if not pub(q) and q["lens"]>=.01],"public":[q for q in Q if pub(q)]}
for g,S in G.items():
    if not S: print(g,"none"); continue
    E=np.array([err(q) for q in S]); off=rms(E[:,1][:,[0,2]])/rms(E[:,0][:,[0,2]]); right=rms(E[:,1,1])-rms(E[:,0,1]); harm=np.percentile(E[:,1,1]-E[:,0,1],95); every=np.percentile(E[:,1]-E[:,0],95)
    print(f"{g:11s} {len(S):3d} sessions, {len({q['twin'] for q in S})} movements | off by 1 %: {off:.2f} of today's ({rms(E[:,0][:,[0,2]]):.1f} -> {rms(E[:,1][:,[0,2]]):.1f}) | right: {right:+.1f} mm ({rms(E[:,0,1]):.1f} -> {rms(E[:,1,1]):.1f}), 95 % of sessions at most {harm:+.1f} | all: 95 % at most {every:+.1f} | worst {E[:,0].max():.0f} -> {E[:,1].max():.0f} | not settled {sum(not q['settled'] for q in S)}")
LIM = {"rig strong": (.7, 2., 6.), "rig weak": (1., 2.5, 8.), "public": (.4, .5, 2.)}; NEW = ("new2", "tum2_ref", "euroc_imu_r"); print(); good = True
for g, S in list(G.items()) + [(k + " / " + n, [q for q in v if q["twin"] == n]) for n in NEW for k, v in G.items()]:
    new = "/" in g; r, a, h = LIM[g.split(" / ")[0]]
    if len(S) < (10 if new else 40): print(g, len(S), "sessions:", "not judged alone" if new else "TOO FEW"); good &= new; continue
    E = np.array([err(q) for q in S]); v = (rms(E[:, 1][:, [0, 2]]) / rms(E[:, 0][:, [0, 2]]), rms(E[:, 1, 1]) - rms(E[:, 0, 1]), float(np.percentile(E[:, 1, 1] - E[:, 0, 1], 95))); ok = v[0] <= r and v[1] <= a and v[2] <= h; good &= ok
    print(f"{g}: {len(S)} sessions, {v[0]:.2f} (limit {r}), {v[1]:+.1f} mm ({a}), 95 % {v[2]:+.1f} mm ({h}): {'holds' if ok else 'MISSED'}")
print("PART 1", "holds" if good else "MISSED")
