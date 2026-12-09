"""Stay in Touch: joint press against the FEM pad, split by where the object sits (pad face vs over the joint),
and how deep each simulator ends inside the rigid joint structure. Writes report/stay_in_touch/data/joint_press_fem_zone.json.

    uv run python joint_press_fem_zone.py
"""
import json, numpy as np, sys
from collections import defaultdict
sys.path.insert(0,'.')
import joint_geometry as J
from joint_press_analyze import load
rows=load()
def rig(r):
    S=J.section(r["variant"],r["q"]); z0=S.touching_z(r["obj"],r["x"])
    return S.rigid_overlap(r["obj"],np.array([r["x"]+r["slide_mm"],z0-r["sink_mm"]]))
fem={(r["variant"],r["q"],r["obj"],r["placement"],r["force"],r["mat"]):r for r in rows if r["model"]=="fem"}
# FEM: rigid contact depth & housing force
print("FEM rigid overlap (geometric) & housing_N by design/mat")
for d in J.DESIGNS:
  for m in ("silicone","tpu"):
    fr=[r for k,r in fem.items() if k[0]==d and k[5]==m]
    ov=np.array([rig(r) for r in fr]); hN=np.array([r["housing_N"] for r in fr])
    t=hN>0.05
    print(f" {d:9s} {m:8s} n={len(fr)} touch_rigid={t.sum():3d}  overlap|touch max={ov[t].max() if t.any() else 0:.3f} p50={np.median(ov[t]) if t.any() else 0:.3f} mm  lost={sum(r['lost'] for r in fr)}")
ZONES={"face":("face-6","face-2"),"joint":("end","quarter","middle")}
sims=["point","hydro","mjwarp","newton_mesh"]
print("\nerror vs FEM, median d_angle / p90 d_angle / median d_sink / rigid-outcome mismatch %")
out={}
for m in ("silicone","tpu"):
  print("==",m)
  for zone,pls in ZONES.items():
    for s in sims:
      line=f" {zone:5s} {s:12s}"
      for d in J.DESIGNS:
        da,ds,mis=[],[],[]
        for r in rows:
          if r["model"]!=s or r["variant"]!=d or r["placement"] not in pls: continue
          f=fem.get((d,r["q"],r["obj"],r["placement"],r["force"],m))
          if not f: continue
          da.append(abs(r["angle_deg"]-f["angle_deg"])); ds.append(abs(r["sink_mm"]-f["sink_mm"]))
          mis.append((rig(r)>0.05)!=(f["housing_N"]>0.05))
        out[(m,zone,s,d)]=dict(n=len(da),da50=float(np.median(da)),da90=float(np.percentile(da,90)),ds50=float(np.median(ds)),rigmis=float(np.mean(mis)))
        line+=f" | {d}: {np.median(da):5.1f}/{np.percentile(da,90):5.1f}° {np.median(ds):4.2f}mm {100*np.mean(mis):3.0f}%"
      print(line)
json.dump({"|".join(k):v for k,v in out.items()},open("../../report/stay_in_touch/data/joint_press_fem_zone.json","w"),indent=1)
