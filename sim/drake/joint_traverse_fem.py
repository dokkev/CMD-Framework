"""Stay in Touch: joint traverse (5 N) against the FEM pad: path deviation |z - z_FEM| over the joint, rigid overlap
beyond FEM's, and the peak vertical speed of the object.

    uv run python joint_traverse_fem.py ../../report/stay_in_touch/data/joint_traverse_fem.json
"""
import sys, json, numpy as np
from collections import defaultdict
sys.path.insert(0,'.')
import joint_geometry as J
I="../isaaclab/logs/stay_in_touch/"
rows=[r for r in json.load(open("logs/joint_traverse.json")) if "traj" in r]
for n in ("mjw_joint_traverse.json","newton_joint_traverse_mesh.json"):
    rows+=[r for r in json.load(open(I+n)) if "traj" in r]
rows=[r for r in rows if r["force"]==5.0]
cache={}
def S(d,q): return cache.get((d,q)) or cache.setdefault((d,q),J.section(d,q))
def prof(r):
    a=np.array(r["traj"]); a=a[a[:,0]>0.3]; s=S(r["variant"],r["q"])
    rig=np.array([s.rigid_overlap(r["obj"],np.array([x,z])) for x,z in a[::2,2:4]])
    vmax=float(np.max(np.abs(np.diff(a[:,3]))/np.maximum(np.diff(a[:,0]),1e-9))) if len(a)>2 else 0
    return a, rig, vmax
fem={}; others=[]
for r in rows:
    a,rig,v=prof(r)
    rec=dict(r=r,a=a,rig=rig,vz=v)
    if r["model"]=="fem": fem[(r["variant"],r["q"],r["obj"],r["mat"])]=rec
    else: others.append(rec)
print("FEM traverse: deepest rigid overlap (mm), per design/mat")
for d in J.DESIGNS:
  for m in ("silicone","tpu"):
    v=[fem[k]["rig"].max() for k in fem if k[0]==d and k[3]==m]
    print(f" {d:9s} {m:8s} n={len(v)} p50 {np.median(v):.2f} max {np.max(v):.2f}  touched {sum(x>0.05 for x in v)}")
res=defaultdict(list)
for o in others:
    r=o["r"]
    for m in ("silicone","tpu"):
        f=fem.get((r["variant"],r["q"],r["obj"],m))
        if not f: continue
        s=S(r["variant"],r["q"]); pl=s.placements()
        lo,hi=sorted([float(s.p_face[0]), float(s.d_face[0])]); lo-=3; hi+=3
        fa=f["a"]; fa=fa[np.argsort(fa[:,2])]
        oa=o["a"]; m_=(oa[:,2]>lo)&(oa[:,2]<hi)&(oa[:,2]>fa[0,2])&(oa[:,2]<fa[-1,2])
        dz=np.abs(oa[m_,3]-np.interp(oa[m_,2],fa[:,2],fa[:,3])) if m_.any() else np.array([0.])
        res[(m,r["model"],r["variant"])].append(dict(dz_max=float(dz.max()),dz_rms=float(np.sqrt(np.mean(dz**2))),
            rig=float(o["rig"].max()),rig_excess=float(o["rig"].max()-f["rig"].max()),vz=o["vz"],vz_fem=f["vz"]))
print("\nvs FEM in the joint zone (5 N): |z - z_FEM| max p50/p90 (mm); rigid overlap excess over FEM p50/max (mm); peak |vz| p50 (mm/s)")
out={}
for m in ("silicone","tpu"):
  print("==",m)
  for s in ("point","hydro","mjwarp","newton_mesh"):
    line=f" {s:12s}"
    for d in J.DESIGNS:
      L=res[(m,s,d)]
      if not L: continue
      dz=[x["dz_max"] for x in L]; ex=[x["rig_excess"] for x in L]; vz=[x["vz"] for x in L]
      out[f"{m}|{s}|{d}"]=dict(n=len(L),dz_p50=float(np.median(dz)),dz_p90=float(np.percentile(dz,90)),ex_p50=float(np.median(ex)),ex_max=float(np.max(ex)),vz_p50=float(np.median(vz)))
      line+=f" | {d}: dz {np.median(dz):4.2f}/{np.percentile(dz,90):4.2f}  ex {np.median(ex):+.2f}/{np.max(ex):+.2f}  vz {np.median(vz):5.0f}"
    print(line)
  fv=[fem[k]["vz"] for k in fem if k[3]==m]
  print("  FEM peak |vz| p50 per design:", {d:round(float(np.median([fem[k]["vz"] for k in fem if k[0]==d and k[3]==m])),0) for d in J.DESIGNS})
json.dump(out,open(sys.argv[1],"w"),indent=1)
