"""Which new recordings count (section 1 of docs/evidence/camera_imu_choice_rule.md), without showing any result. Runs only the first step that all three methods share (camera_imu_rotation).
Prints turning, correlation, IMU support, what timed each stream, and the share of pictures with the board. Everything else the run says (rotation, time shift, halves, verdict) is neither printed nor kept: the workspace is removed.
usage: e41_which_count.py <mscal> <intrinsics.json> <target.json> <recording folder>..."""
import json,os,shutil,subprocess,sys,tempfile
binary,intr,target=os.path.abspath(sys.argv[1]),json.load(open(sys.argv[2])),json.load(open(sys.argv[3])); I=intr.get("values",intr); base=os.path.abspath("build/which_count"); os.makedirs(base,exist_ok=True)
for path in sys.argv[4:]:
    top=tempfile.mkdtemp(dir=base); ws=top+"/ws"; env=dict(os.environ,MSCAL_WORKSPACE=ws,OMP_NUM_THREADS="8")
    def cli(*a,ok=True):
        p=subprocess.run([binary,*a],env=env,capture_output=True,text=True)
        if ok and p.returncode: shutil.rmtree(top); sys.exit(f"{path}: step '{a[0]} {a[1] if a[0]!='init' else ''}' failed: {p.stderr[-300:]}")
        return p.stdout
    i=I["intrinsics"]; open(top+"/cam.yaml","w").write(f"cam0:\n  camera_model: pinhole\n  distortion_model: radtan\n  distortion_coeffs: {I['distortion']['coefficients']}\n  intrinsics: {[i['fx'],i['fy'],i['cx'],i['cy']]}\n  resolution: [{I['width']}, {I['height']}]\n")
    target["edge_margin_px"]=0  # as in the table of the rule: tags at the edge kept, whatever the program has as default
    cli("init",ws); cli("sensor","add","cam0","--role","camera"); cli("sensor","add","imu0","--role","imu"); cli("params","import",top+"/cam.yaml","--format","kalibr_camchain","--kind","camera_intrinsics","--sensor","cam0","--source-type","reference_dataset"); par=cli("params","list").split()[0]
    cli("dataset","import",path,"--bind","cam0=cam0","--bind","imu0=imu0")
    cli("task","create","--kind","camera_imu_rotation","--sensor","cam0","--sensor","imu0","--dataset","latest","--set","target="+json.dumps(target),"--set","threads=8","--input",f"intrinsics={par}")
    cli("run","latest",ok=False); v=cli("validate","latest",ok=False); r=json.load(open([os.path.join(ws,"runs",x,"run.json") for x in os.listdir(ws+"/runs")][0])); d=r["diagnostics"] or {}; print(os.path.basename(path.rstrip("/")),"|",r["algorithm_id"],r["algorithm_version"])
    if r["status"]!="succeeded": print("   does not count: the first step gave nothing")
    n=0
    for l in v.splitlines():
        q=l.split()
        if len(q)>2 and q[2] in ("rotational_excitation","correlation_peak","imu_support"): n+=q[0]=="passed"; print("  ",q[0],q[2]," ".join(q[3:6]))
    t=[x["timed_by"]+(f" ({x['reason']})" if x.get("reason") else "") for x in d.get("stream_times",[])]; print("   timed by:",t,"->","uneven" if not t or any(x.startswith("arrival") for x in t) else "steady"); print(f"   board found in {d.get('frames_posed',0)} of {d.get('frames',0)} pictures"); print("   ->","COUNTS" if n==3 and r["status"]=="succeeded" else "does not count"); shutil.rmtree(top)
