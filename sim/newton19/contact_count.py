"""Stay in Touch Track A (A5 follow-up): why does one calibrated point-contact stiffness generalize on some pad
profiles and not on others?

curvature.py's scenes are rerun with a per-contact record (solver contacts: position, normal, penetration, normal
force, which shapes) and the object's full pose at the end of each load, so that

1. the profiles' large errors are split into calibration error and contact-generation failure (the object passing
   the pad's surface or its backing), and the off-centre sphere is re-measured with its actual lateral position;
2. the hypothesis is tested: a profile generalizes when the number of point contacts follows the object's shape (and
   so the true contact area), and fails when the pad's shape fixes it. Each profile is run at its calibrated
   stiffness (curvature.json) and at 0.5x and 2x of it.

Run with Newton 1.9 (contact_count.py out.json)."""
import json, os, sys
import numpy as np
from scipy.spatial.transform import Rotation as Rn
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import curvature as cv

PROFILES = ["flat (box)", "dome 0.5x0.5", "dome 1x1", "transverse 1", "transverse 3", "longitudinal 1",
            "rounded flat (ellipse 6)", "half-ellipse (ellipse 4)", "sine-wave (V1W)"]
CAL = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "curvature.json")))


def run(profile, case, ke, mode="point", dt=1 / 240, sub=4, hold=90):
    obj, loads, y_off, yaw = cv.CASES[case]
    model, pipe, solver, R = cv.scene(profile, obj, mode, ke, yaw, y_off)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    g2s = solver.mjc_geom_to_newton_shape.numpy(); g2s = g2s[0] if g2s.ndim == 2 else g2s
    top = cv.surface_height(profile, y_off); out = []
    for F in loads:
        for i in range(hold):
            for _ in range(sub):
                q_ = s0.body_q.numpy()[0]; v_ = s0.body_qd.numpy()[0]; fl = -cv.LAT_K * (q_[:2] - np.array([0.0, y_off])) - cv.LAT_C * v_[:2]
                s0.clear_forces(); s0.body_f.assign(np.array([[fl[0], fl[1], -F, 0, 0, 0]], np.float32))
                pipe.collide(s0, con); solver.step(s0, s1, ctl, con, dt / sub); s0, s1 = s1, s0
        q = s0.body_q.numpy()[0]
        if not np.isfinite(q).all(): out.append({"F": F, "lost": True}); break
        d = solver.mjw_data; n = int(d.nacon.numpy()[0]); cs = []
        if n:
            adr = d.contact.efc_address.numpy()[:n]; adr = adr[:, 0] if adr.ndim == 2 else adr
            f = d.efc.force.numpy(); fn = f[0, adr] if f.ndim == 2 else f[adr]
            geom = d.contact.geom.numpy()[:n]; pos = d.contact.pos.numpy()[:n]; fr = d.contact.frame.numpy()[:n]; dist = d.contact.dist.numpy()[:n]
            for k in range(n):
                shapes = [int(g2s[g]) for g in geom[k]]
                cs.append({"pos_mm": (pos[k] * 1e3).round(2).tolist(), "normal": fr[k][0].round(3).tolist(), "pen_mm": float(-dist[k] * 1e3),
                           "fn_N": float(fn[k]), "backing": 1 in shapes})  # shape 0: pad, 1: backing, 2: object
        tilt = float(np.degrees(Rn.from_quat(q[3:]).magnitude()))
        lateral = float(np.hypot(q[0], q[1] - y_off) * 1e3)
        depth = (top + R * 1e3) - q[2] * 1e3
        top_here = cv.surface_height(profile, q[1]) if obj == "sphere" else top  # the surface under where the sphere is
        out.append({"F": F, "lost": False, "depth_mm": float(depth), "depth_at_position_mm": float(top_here + R * 1e3 - q[2] * 1e3),
                    "x_mm": float(q[0] * 1e3), "y_mm": float(q[1] * 1e3), "lateral_mm": lateral, "tilt_deg": tilt, "z_mm": float(q[2] * 1e3),
                    "contacts": len(cs), "backing_contacts": sum(c["backing"] for c in cs), "fn_sum_N": float(sum(c["fn_N"] for c in cs)), "per_contact": cs})
    return out


if __name__ == "__main__":
    path = sys.argv[1]; out = json.load(open(path)) if os.path.exists(path) else {}
    only = sys.argv[2].split(",") if len(sys.argv) > 2 else None
    for pname in PROFILES:
        if only and pname not in only: continue
        prof = cv.PROFILES[pname]; ke0 = CAL[pname]["ke_calibrated"]
        for kf in (1.0, 0.5, 2.0):
            for case in cv.CASES:
                k = f"{pname}|{case}|ke{kf:g}"
                if k in out: continue
                r = run(prof, case, ke0 * kf); out[k] = r
                print(k, " ; ".join("LOST" if p.get("lost") else f"F{p['F']:g} d{p['depth_mm']:.2f} n{p['contacts']} back{p['backing_contacts']} tilt{p['tilt_deg']:.0f} lat{p['lateral_mm']:.1f}" for p in r), flush=True)
                json.dump(out, open(path, "w"), indent=1)
        for case in cv.CASES:  # the hydroelastic reference with positions (for the off-centre sphere)
            k = f"{pname}|{case}|hydro"
            if k in out: continue
            r = run(prof, case, cv.KE0, mode="hydro"); out[k] = [{a: b for a, b in p.items() if a != "per_contact"} for p in r]
            print(k, " ; ".join("LOST" if p.get("lost") else f"F{p['F']:g} d{p['depth_mm']:.2f} dpos{p['depth_at_position_mm']:.2f} n{p['contacts']} lat{p['lateral_mm']:.1f}" for p in r), flush=True)
            json.dump(out, open(path, "w"), indent=1)
