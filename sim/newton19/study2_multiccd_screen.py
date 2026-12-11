"""SiT Study 2, MultiCCD screening A1: contact generation and static indentation with multi-CCD on (and off, matched).

Held indenter (as S2-1/S2-2), loads 2 / 5 / 20 N, nominal training contact model, MuJoCo-Warp collision. At the end
of each load, every force-carrying contact on the object is recorded: position, normal, normal force, the other
shape (pad piece or backing). Run twice, SIT_MULTICCD=0 and =1 (only the solver flag differs):

    SIT_MULTICCD=1 SIT_COLLISION=mujoco SIT_CONTACT_MODEL=train SIT_SUBSTEPS=1 python study2_multiccd_screen.py out.json"""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import curvature as cv

PADS = {"C": "half-ellipse (ellipse 4)", "F": "rounded flat (ellipse 6)", "flat": "flat (box)", "W": "sine-wave (V1W)", "bump": "bump"}
OBJECTS = {"sphere": ("sphere", 0.0), "cylinder_across": ("cylinder", 0.0), "cylinder_along": ("cylinder", 90.0), "cube": ("flat", 0.0), "bar": ("bar10", 0.0)}


def contacts_detail(solver, model):
    d = solver.mjw_data; n = int(d.nacon.numpy()[0]); out = []
    if n == 0: return out
    g2s = solver.mjc_geom_to_newton_shape.numpy(); g2s = g2s[0] if g2s.ndim == 2 else g2s
    adr = d.contact.efc_address.numpy()[:n]; adr = adr[:, 0] if adr.ndim == 2 else adr
    f = d.efc.force.numpy(); f = f[0] if f.ndim == 2 else f
    geom = d.contact.geom.numpy()[:n]; pos = d.contact.pos.numpy()[:n]; fr = d.contact.frame.numpy()[:n]; dist = d.contact.dist.numpy()[:n]
    for k in range(n):
        s = [int(g2s[g]) for g in geom[k]]
        if 0 not in s or adr[k] < 0 or f[adr[k]] <= 1e-4: continue
        sign = 1.0 if s[1] == 0 else -1.0
        other = s[0] if s[1] == 0 else s[1]
        out.append({"pos_mm": (pos[k] * 1e3).round(2).tolist(), "normal": (sign * fr[k][0]).round(3).tolist(), "fn_N": round(float(f[adr[k]]), 3),
                    "pen_mm": round(float(-dist[k] * 1e3), 3), "backing": other == model.sit_backing_shape})
    return out


def press(pad, oname):
    prof = cv.PROFILES[PADS[pad]]; obj, yaw = OBJECTS[oname]
    model, pipe, solver, R = cv.scene(prof, obj, "point", cv.TRAIN_KE, yaw, 0.0, inertia=10.0)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts(); res = []
    for F in (2.0, 5.0, 20.0):
        zs = []
        for i in range(90):
            q = s0.body_q.numpy()[0]; v = s0.body_qd.numpy()[0]
            s0.clear_forces(); s0.body_f.assign(np.array([[-300 * q[0] - 3 * v[0], -300 * q[1] - 3 * v[1], -F, 0, 0, 0]], np.float32))
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, 1 / 240); s0, s1 = s1, s0
            zs.append(s0.body_q.numpy()[0][2])
        z = np.array(zs[-30:])
        if not np.isfinite(z).all(): res.append({"F": F, "status": "diverged"}); break
        c = contacts_detail(solver, model)
        res.append({"F": F, "status": "held", "depth_mm": float((R - z.mean()) * 1e3), "std_mm": float(z.std() * 1e3),
                    "reported": int(solver.mjw_data.nacon.numpy()[0]), "active": len(c), "backing_active": sum(x["backing"] for x in c),
                    "fn_max_share": float(max([x["fn_N"] for x in c] or [0]) / max(sum(x["fn_N"] for x in c), 1e-9)), "contacts": c})
    return res, cv.effective_config(solver)


if __name__ == "__main__":
    path = sys.argv[1]; out = json.load(open(path)) if os.path.exists(path) else {}
    pads = sys.argv[2].split(",") if len(sys.argv) > 2 else ["C", "F", "flat"]
    for pad in pads:
        for o in OBJECTS:
            k = f"{pad}|{o}"
            if k in out: continue
            r, cfg = press(pad, o); out[k] = r; out["_config"] = cfg
            print(k, [(p["F"], round(p.get("depth_mm", float("nan")), 3), p.get("active"), p.get("backing_active")) for p in r], flush=True)
            json.dump(out, open(path, "w"), indent=1)
