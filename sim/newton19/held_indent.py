"""SiT Study 2, constrained indentation (formulation §2): the indenter's lateral position is guided and its orientation
held by a large rotational inertia; loads 2, 5, 20 N. Objects: sphere R10, cylinder R5 x 16 mm across and along,
10 mm cube, the hand tasks' 10 mm square bar 70 mm long. Run under each point-contact implementation:

    SIT_COLLISION=mujoco SIT_CONTACT_MODEL=train SIT_SUBSTEPS=1 <python> held_indent.py out.json

with the Isaac Lab environment's python (Newton 1.6.1, MuJoCo-Warp 3.12: the training engine) or Newton 1.9's
(MuJoCo-Warp 4.1); SIT_COLLISION=newton for Newton's collision pipeline. Depth is from the nominal face."""
import sys, os, json; sys.path.insert(0, "/home/dk/workspace/cmd_framework/sim/newton19")
import curvature as cv, numpy as np
out={}
for pn in ["flat (box)","rounded flat (ellipse 6)","half-ellipse (ellipse 4)","sine-wave (V1W)"]:
  prof=cv.PROFILES[pn]
  for obj,yaw in [("sphere",0.0),("cylinder",0.0),("cylinder",90.0),("flat",0.0),("bar10",0.0)]:
    model, pipe, solver, R = cv.scene(prof, obj, "point", cv.TRAIN_KE if cv.CONTACT_MODEL=="train" else cv.KE0, yaw, 0.0, inertia=10.0)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts(); res=[]
    sub=cv.SUBSTEPS; dt=1/240/sub
    for F in (2.0, 5.0, 20.0):
      for i in range(90):
        for _ in range(sub):
          q=s0.body_q.numpy()[0]; v=s0.body_qd.numpy()[0]; fl=-300*q[:2]-3*v[:2]
          s0.clear_forces(); s0.body_f.assign(np.array([[fl[0],fl[1],-F,0,0,0]], np.float32))
          pipe.collide(s0, con); solver.step(s0, s1, ctl, con, dt); s0, s1 = s1, s0
      q=s0.body_q.numpy()[0]; n=int(solver.mjw_data.nacon.numpy()[0])
      d=(R-q[2])*1e3 + cv.surface_height(prof,0.0) if np.isfinite(q).all() else float('nan')
      res.append((F, round(float(d),3), n)); 
      if not np.isfinite(d) or d>4.0: break
    k=f"{pn}|{obj}{'' if yaw==0 else '_along'}"; out[k]=res
    print(k, res, flush=True)
json.dump(out, open(sys.argv[1],'w'), indent=1)
