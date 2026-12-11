"""SiT Study 2: contact-level logging that separates active from inactive contacts.

MuJoCo-Warp reports every contact within the geoms' margin/gap (the training model's gap is 10 mm), so a raw contact
count includes contacts that carry no force (e.g. the backing below an object resting on the pad). Here a contact is
**active** when its normal constraint force exceeds ``ACTIVE_N``; per call this returns the active contacts on the
object, those whose other geom is the backing (rigid structure behind the pad), the total normal force on the
object, the force-weighted contact normal (pointing into the object), and the deepest penetration among active
contacts. Works for MuJoCo-Warp collision and for Newton-supplied contacts (point and hydroelastic)."""
import numpy as np

ACTIVE_N = 1e-4  # N


def contact_state(solver, model):
    d = solver.mjw_data
    n = int(d.nacon.numpy()[0])
    out = {"n_reported": n, "n_active": 0, "n_backing_active": 0, "fn_total": 0.0, "fn_backing": 0.0,
           "normal": [0.0, 0.0, 0.0], "pen_max_mm": 0.0}
    if n == 0:
        return out
    g2s = solver.mjc_geom_to_newton_shape.numpy(); g2s = g2s[0] if g2s.ndim == 2 else g2s
    adr = d.contact.efc_address.numpy()[:n]; adr = adr[:, 0] if adr.ndim == 2 else adr
    f = d.efc.force.numpy(); f = f[0] if f.ndim == 2 else f
    geom = d.contact.geom.numpy()[:n]; frame = d.contact.frame.numpy()[:n]; dist = d.contact.dist.numpy()[:n]
    obj = model.sit_obj_shape
    backs = set(getattr(model, "sit_backing_shapes", [model.sit_backing_shape]))
    N = np.zeros(3)
    for k in range(n):
        s = [int(g2s[g]) for g in geom[k]]
        if obj not in s or adr[k] < 0:
            continue
        fn = float(f[adr[k]])
        if fn <= ACTIVE_N:
            continue
        sign = 1.0 if s[1] == obj else -1.0  # the frame's normal points from geom 1 to geom 2
        out["n_active"] += 1; out["fn_total"] += fn
        N += sign * fn * frame[k][0]
        out["pen_max_mm"] = max(out["pen_max_mm"], float(-dist[k] * 1e3))
        if backs & set(s):
            out["n_backing_active"] += 1; out["fn_backing"] += fn
    nn = np.linalg.norm(N)
    out["normal"] = (N / nn).tolist() if nn > 0 else [0.0, 0.0, 0.0]
    return out
