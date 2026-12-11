"""SiT Study 2: prescribed-velocity sliding of a 10 mm cube on a flat box pad, in CPU MuJoCo and in MuJoCo-Warp from the
same MJCF (no Newton conversion), multi-CCD off and on.

The cube moves on two slide joints: x driven at a prescribed speed by a velocity actuator (integrated implicitly by
``implicitfast``), z free; no y or rotational freedom. A constant normal load is applied as an external force. The
contact model is the training hand's (solref 0.012 s / 1, solimp (0.95, 0.99, 0.001, 0.5, 2), condim 4, torsional
friction 0.003 m, pad friction 1.3 vs 0.5 (MuJoCo takes the maximum), elliptic cone, impratio 1000, margin 0 and gap 0 (MuJoCo's
standard: in plain MJCF, margin 0 with the training model's gap 10 mm activates a contact only beyond 10 mm of
penetration, and margin 10 mm makes the object float at 10 mm; Newton handles its gap differently, so its
candidate-contact behaviour is not reproduced here), Newton solver, 100 iterations, dt 1/240 s).

Measured over the traverse (after the load ramp and a settle): height range and its step-to-step jumps, the
actuator's force (the friction reaction) mean and std, active (force-carrying) contacts and their changes per
second.

    python mjcf_slide.py out.json [cpu,warp] [loads]"""
import json, os, sys
import numpy as np
import mujoco

XML = """
<mujoco>
  <option timestep="{dt}" integrator="implicitfast" cone="elliptic" impratio="1000" solver="Newton" iterations="100" tolerance="1e-6">
    <flag multiccd="{mccd}"/>
  </option>
  <default>
    <geom solref="0.012 1" solimp="0.95 0.99 0.001 0.5 2" margin="0" gap="0"/>
  </default>
  <worldbody>
    <geom name="pad" type="box" size="0.02 0.0095 0.002" pos="0 0 -0.002" friction="1.3 0.003 0.0001" condim="4"/>
    <geom name="backing" type="box" size="0.02 0.0095 0.005" pos="0 0 -0.009" friction="0.5 0.003 0.0001" condim="3"/>
    <body name="cube" pos="{x0} 0 {z0}">
      <joint name="x" type="slide" axis="1 0 0" damping="0"/>
      <joint name="z" type="slide" axis="0 0 1" damping="0"/>
      <geom name="obj" type="{otype}" size="{osize}" mass="0.03" friction="0.5 0.003 0.0001" condim="4" {oextra}/>
    </body>
  </worldbody>
  <actuator>
    <velocity name="vx" joint="x" kv="{kv}"/>
  </actuator>
</mujoco>
"""
OBJECTS = {"cube": ("box", "0.005 0.005 0.005", "", 0.005), "sphere": ("sphere", "0.01", "", 0.01),
           "cylinder": ("cylinder", "0.005 0.008", 'euler="90 0 0"', 0.005)}


def model(obj, mccd, dt=1 / 240, kv=3.0e3, x0=-0.012):  # kv: 2.6 N of friction costs 0.9 mm/s of speed error
    t, size, extra, R = OBJECTS[obj]
    return mujoco.MjModel.from_xml_string(XML.format(dt=dt, mccd="enable" if mccd else "disable", x0=x0, z0=R + 0.0003, otype=t, osize=size, oextra=extra, kv=kv)), R + 0.0003


def run(engine, obj, mccd, F, speed=0.008, span=0.024):
    m, z_start = model(obj, mccd); R = OBJECTS[obj][3]
    d = mujoco.MjData(m)
    if engine == "warp":
        import mujoco_warp as mjw, warp as wp
        mm = mjw.put_model(m); dd = mjw.put_data(m, d, nconmax=64, njmax=512)
    body = m.body("cube").id; zq = m.joint("z").qposadr[0]; xq = m.joint("x").qposadr[0]
    n_ramp, n_settle = 60, 60; n_move = int(span / speed / m.opt.timestep) + 30; rec = []
    for i in range(n_ramp + n_settle + n_move):
        load = F * min(1.0, (i + 1) / n_ramp)
        ctrl = speed * min(1.0, max(0.0, (i - n_ramp - n_settle + 1) / 60))  # a step in the speed command launches the object (elliptic cone, impratio 1000)
        if engine == "cpu":
            d.xfrc_applied[body, 2] = -load; d.ctrl[0] = ctrl
            mujoco.mj_step(m, d)
            qpos, act = d.qpos.copy(), float(d.actuator_force[0])
            ncon = d.ncon; active = 0
            for k in range(ncon):
                c = d.contact[k]
                if c.efc_address >= 0 and d.efc_force[c.efc_address] > 1e-4 and (m.geom_bodyid[c.geom1] == body or m.geom_bodyid[c.geom2] == body): active += 1
        else:
            xf = dd.xfrc_applied.numpy(); xf[0, body, 2] = -load; dd.xfrc_applied.assign(xf)
            cc = dd.ctrl.numpy(); cc[0, 0] = ctrl; dd.ctrl.assign(cc)
            mjw.step(mm, dd)
            qpos = dd.qpos.numpy()[0]; act = float(dd.actuator_force.numpy()[0, 0])
            n = int(dd.nacon.numpy()[0]); active = 0
            if n:
                adr = dd.contact.efc_address.numpy()[:n]; adr = adr[:, 0] if adr.ndim == 2 else adr
                f = dd.efc.force.numpy(); f = f[0] if f.ndim == 2 else f
                active = int(sum(1 for k in range(n) if adr[k] >= 0 and f[adr[k]] > 1e-4))
        if not np.isfinite(qpos).all(): return {"status": "diverged", "step": i}
        rec.append((qpos[xq], qpos[zq], act, active))
    a = np.array(rec)[n_ramp + n_settle + 60:]  # after the speed ramp
    z = z_start + a[:, 1]; dt = m.opt.timestep  # slide qpos is the displacement from the body's start
    return {"status": "ok", "x_travel_mm": float((a[-1, 0] - a[0, 0]) * 1e3), "depth_mean_mm": float((R - z.mean()) * 1e3),
            "z_range_mm": float((z.max() - z.min()) * 1e3), "z_jump_max_mm": float(np.abs(np.diff(z)).max() * 1e3),
            "reaction_mean_N": float(-a[:, 2].mean()), "reaction_std_N": float(a[:, 2].std()),
            "active_median": float(np.median(a[:, 3])), "active_min": int(a[:, 3].min()), "active_max": int(a[:, 3].max()),
            "active_changes_per_s": float((np.diff(a[:, 3]) != 0).sum() / (len(a) * dt))}


if __name__ == "__main__":
    path = sys.argv[1]; out = json.load(open(path)) if os.path.exists(path) else {}
    engines = sys.argv[2].split(",") if len(sys.argv) > 2 else ["cpu"]
    loads = [float(x) for x in sys.argv[3].split(",")] if len(sys.argv) > 3 else [1.0, 2.0, 5.0]
    out.setdefault("_versions", {})["mujoco"] = mujoco.__version__
    for eng in engines:
        if eng == "warp":
            import mujoco_warp; out["_versions"]["mujoco_warp"] = getattr(mujoco_warp, "__version__", "?")
        for obj in ("cube", "sphere"):
            for mccd in (0, 1):
                for F in loads:
                    k = f"{eng}|{obj}|mccd{mccd}|F{F:g}"
                    if k in out: continue
                    out[k] = run(eng, obj, mccd, F); print(k, out[k], flush=True)
                    json.dump(out, open(path, "w"), indent=1)
