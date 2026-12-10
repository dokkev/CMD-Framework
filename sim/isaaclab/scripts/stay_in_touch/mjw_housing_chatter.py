"""Stay in Touch: why a stiffer housing contact makes MuJoCo penetrate the rigid bar more, not less. Sphere R10 pressed at 5 N
onto the CFL bar (q 0, middle of the gap), CPU MuJoCo, training settings except the bar/housing solimp. With d -> 1 the
object never settles: it rebounds, loses contact and re-arrives deep (chatter), instead of resting at the relaxation depth.

    uv run python scripts/stay_in_touch/mjw_housing_chatter.py
"""
import sys, json, numpy as np, mujoco
sys.path.insert(0,"scripts/stay_in_touch")
import mjw_joint_press as M, joint_geometry as J
S=J.section("cfl",0); x=49.4; z=S.touching_z("sphere",x)
TR={}
for name,h in (("soft",None),("d0.9999",(0.012,0.9999,0.9999)),("d0.999",(0.012,0.999,0.999)),("d0.99",(0.012,0.99,0.99))):
  xml,_=M.mjcf("cfl",0,"sphere",x,z,housing=h)
  m=mujoco.MjModel.from_xml_string(xml); d=mujoco.MjData(m); d.qpos[:]=[x*1e-3,z*1e-3]
  zs=[]
  for i in range(int(0.8/m.opt.timestep)):
    d.qfrc_applied[:]=[0,-5.0]; mujoco.mj_step(m,d); zs.append((z-d.qpos[1]*1e3, d.qvel[1]*1e3, d.efc_force[:d.nefc].sum() if d.nefc else 0))
  zs=np.array(zs)
  TR[name]=zs[:,0].round(4).tolist()
  print(name, "sink at steps 1,3,10,30,100,190:", np.round(zs[[0,2,9,29,99,-1],0],3), "vz", np.round(zs[[0,2,9,29,99,-1],1],1), "efc", np.round(zs[[0,2,9,29,99,-1],2],2))

out = __import__("pathlib").Path(__file__).resolve().parents[4] / "report/stay_in_touch/data/mech_chatter.json"
out.write_text(json.dumps({"dt": 1 / 240, "force_N": 5.0, "sink_mm": TR,
                           "source": "sim/isaaclab/scripts/stay_in_touch/mjw_housing_chatter.py"}))
