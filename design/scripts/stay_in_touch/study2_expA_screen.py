"""SiT Study 2, Experiment A: which surface parameters make sparse point contacts preserve the preload-dependent wrench
of a pad's own surface? Static, analytical screening (no dynamics).

Per morphology (SSoT ``PadGeometry`` + its collision representation):
- reference: the Winkler foundation on the morphology's own face (``Foundation``, k_a = 1e9 Pa/m);
- morphology-constrained sparse representation: one equal-stiffness unilateral spring per collision shape, as a point
  contact pipeline with multi-CCD off generates it against a flat face: a sphere at its point closest to the face, a
  hull at its deepest vertex, a box base at the overlap's four corners (box-box), a single smooth hull at its deepest
  vertex. Its stiffness is fitted once (block centred, 0 deg, 5 N: same approach as the reference) and frozen.
Indenters: 16 x 16 mm block and 10 mm cube (flat faces), centred at positions sampled over one feature cell
(phases (0,0), (1/2,0), (0,1/2), (1/2,1/2), (1/4,1/4) of the pitch) and one near-edge position; tilt about x and y,
+-0.25..4 deg; F = 2, 5 N. Measurand: vertical-force CoP across the tilt axis (``wrench.cop_vertical``).

Outputs per morphology: CoP RMS against its own reference (all conditions; mean over positions and worst position),
the reference's own CoP at 4 deg (utility: how far the support can move), feature count, active elements, and
lambda = pitch / characteristic contact length (the reference's active extent across the tilt axis at 0 deg).

    uv run python scripts/stay_in_touch/study2_expA_screen.py
"""

from __future__ import annotations

import json
import time
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from scipy.optimize import brentq

from core.contact_mechanics.foundation import Block, Foundation
from core.contact_surface import CollisionSpec, PadGeometry, PadSpec, collision_shapes, pad

MM = 1e-3
KA = 1e9
TILTS = (-4.0, -2.0, -1.0, -0.5, -0.25, 0.25, 0.5, 1.0, 2.0, 4.0)
ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "report/SiT/data/study2_analysis/expA_screen.json"


def bump(pitch, R=1.5, relief=0.8, arrangement="grid", base=0.0):
    nx = int(np.floor((20 - R) / pitch)); ny = int(np.floor((9.5 - R) / pitch))
    g = PadGeometry("bump", bump_radius_mm=R, relief_mm=relief, pitch_mm=pitch, bump_grid_mm=(-nx * pitch, nx * pitch, -ny * pitch, ny * pitch),
                    arrangement=arrangement, base_ellipse_mm=base)
    return PadSpec(f"bump_p{pitch:g}_R{R:g}_e{relief:g}_{arrangement}" + (f"_base{base:g}" if base else ""), g, CollisionSpec("primitive_array"))


def morphologies():
    m = {s.pad_id: s for s in (bump(p) for p in (2, 3, 4, 6, 8))}
    for s in (bump(4, arrangement="staggered"), bump(6, arrangement="staggered"), bump(4, relief=0.4), bump(4, relief=1.2),
              bump(4, R=1.0), bump(4, R=2.5), bump(4, base=3.2), bump(6, base=3.2)):
        m[s.pad_id] = s
    for name in ("W", "flat", "F", "C"):
        m[name] = pad(name)
    for name in ("F", "C"):  # multi-CCD on: contacts near the footprint's corners (S2-31)
        m[name + "+mccd"] = replace(pad(name), pad_id=name + "+mccd")
    return m


def plane_z(x, y, d, ax, ay, o):
    return -d + ax * (y - o[1]) - ay * (x - o[0])


_GRID = {}


def _face_samples(spec):
    """A single smooth hull's top face sampled at 0.25 mm (its deepest point under a plane is where the pipeline puts the
    one contact with multi-CCD off)."""
    if spec.pad_id not in _GRID:
        from core.contact_surface import face_height
        g = spec.geometry; xs = np.arange(-g.length_mm / 2, g.length_mm / 2 + 1e-9, 0.25); ys = np.arange(-g.width_mm / 2, g.width_mm / 2 + 1e-9, 0.25)
        X, Y = np.meshgrid(xs, ys); _GRID[spec.pad_id] = np.column_stack([X.ravel() * MM, Y.ravel() * MM, face_height(g, X, Y).ravel() * MM])
    return _GRID[spec.pad_id]


def sparse_points(spec, half, o, d, ax, ay):
    """Contact points (x, y) and compressions of the morphology-constrained representation."""
    pts, dels = [], []
    if spec.collision.representation == "hull":  # one smooth hull: its deepest point (multi-CCD off) or the footprint's corners (on)
        S = _face_samples(spec); hx, hy = half
        m = (np.abs(S[:, 0] - o[0]) <= hx) & (np.abs(S[:, 1] - o[1]) <= hy); S = S[m]
        pen = S[:, 2] - plane_z(S[:, 0], S[:, 1], d, ax, ay, o)
        if spec.pad_id.endswith("+mccd"):  # up to four points at the penetrating region's diagonal extremes (multi-CCD's spread)
            act = pen > 0
            if act.sum() >= 4:
                Sa, pa = S[act], pen[act]
                idx = sorted({int(np.argmax(sx * (Sa[:, 0] - o[0]) + sy * (Sa[:, 1] - o[1]))) for sx in (-1, 1) for sy in (-1, 1)})
                return Sa[idx, :2], pa[idx]
        i = int(np.argmax(pen)); return S[i:i + 1, :2], pen[i:i + 1]
    hx, hy = half
    inside = lambda x, y: abs(x - o[0]) <= hx + 1e-12 and abs(y - o[1]) <= hy + 1e-12
    gx, gy = -ay, ax  # slope of the face plane
    for s in collision_shapes(spec):
        if s.kind == "sphere":  # sphere against the face rectangle: the closest point of the (tilted) rectangle to the centre
            R = s.size[0]; c = np.array(s.pos)
            qx = np.clip(c[0], o[0] - hx, o[0] + hx); qy = np.clip(c[1], o[1] - hy, o[1] + hy)
            nrm = np.array([-gx, -gy, 1.0]); nrm /= np.linalg.norm(nrm)
            if abs(qx - c[0]) < 1e-15 and abs(qy - c[1]) < 1e-15:  # centre above the face: the plane's closest point
                pen = R - (plane_z(c[0], c[1], d, ax, ay, o) - c[2]) * nrm[2]; p = c + R * nrm
                if pen > -R:
                    pts.append(p[:2]); dels.append(pen)
            else:  # beyond the face's edge: distance to the edge point (rim contact)
                q = np.array([qx, qy, plane_z(qx, qy, d, ax, ay, o)]); dist = np.linalg.norm(q - c)
                if dist < 2 * R:
                    pts.append(q[:2]); dels.append(R - dist if q[2] > c[2] else R + dist)
        elif s.kind == "hull":
            v = np.asarray(s.vertices) + np.array(s.pos)
            msk = [inside(x, y) for x, y in v[:, :2]]
            if any(msk):
                vv = v[np.array(msk)]; pen = vv[:, 2] - plane_z(vv[:, 0], vv[:, 1], d, ax, ay, o); i = int(np.argmax(pen))
                pts.append(vv[i, :2]); dels.append(pen[i])
        else:  # box: the four corners of its top face's overlap with the indenter footprint
            c = np.array(s.pos); top = c[2] + s.size[2]
            x0, x1 = max(c[0] - s.size[0], o[0] - hx), min(c[0] + s.size[0], o[0] + hx)
            y0, y1 = max(c[1] - s.size[1], o[1] - hy), min(c[1] + s.size[1], o[1] + hy)
            if x0 < x1 and y0 < y1:
                for x in (x0, x1):
                    for y in (y0, y1):
                        pts.append(np.array([x, y])); dels.append(top - plane_z(x, y, d, ax, ay, o))
    return np.array(pts), np.array(dels)


def sparse_solve(spec, half, o, F, ax, ay, k):
    f = lambda d: k * np.clip(sparse_points(spec, half, o, d, ax, ay)[1], 0, None).sum() - F
    d = brentq(f, -4 * MM, 8 * MM, xtol=1e-13)
    P, de = sparse_points(spec, half, o, d, ax, ay); fi = k * np.clip(de, 0, None)
    return d, (fi[:, None] * P).sum(0) / fi.sum(), int((fi > 0).sum())


def ref_solve(fnd, blk, o, F, ax, ay):
    d = fnd.equilibrium(blk, F, alpha=(ax, ay), o=o)
    return d, fnd.wrench(blk, (d, ax, ay), o)[3], fnd


def positions(spec):
    g = spec.geometry; p = g.pitch_mm if g.profile == "bump" else (g.wavelength_mm / 2 if g.profile == "wave" else 4.0)
    ph = [(0, 0), (0.5, 0), (0, 0.5), (0.5, 0.5), (0.25, 0.25)]
    return [(a * p * MM, b * p * MM) for a, b in ph], p


def run(item):
    name, spec = item
    t0 = time.time()
    fnd = Foundation(spec.geometry, k_a=KA, n=320)
    feats = len(collision_shapes(spec))
    res = {"pad": name, "features": feats, "geometry": spec.to_dict()["geometry"], "objects": {}}
    pos, pitch = positions(spec)
    for oname, half in (("block16", (8 * MM, 8 * MM)), ("cube10", (5 * MM, 5 * MM))):
        blk = Block(*half)
        # calibrate the sparse stiffness: block at the first position, 0 deg, 5 N -> same approach as the reference
        d_ref = fnd.equilibrium(blk, 5.0, o=pos[0])
        k = 5.0 / np.clip(sparse_points(spec, half, pos[0], d_ref, 0.0, 0.0)[1], 0, None).sum()  # same approach as the reference at 5 N
        per_pos = []
        edge_o = (0.0, (9.5 * MM - half[1]))  # near-edge: the indenter's side at the pad's side
        for o in pos + [edge_o]:
            errs, refcop4, actn, Lc = [], [], [], None
            for F in (2.0, 5.0):
                for axis in ("x", "y"):
                    if Lc is None and axis == "x":
                        dd = fnd.equilibrium(blk, F, o=o); pr = fnd.pressure(blk, (dd, 0, 0), o) > 0
                        ys = fnd.Y[pr]; Lc = float(ys.max() - ys.min()) if pr.any() else np.nan
                    for t in TILTS:
                        th = np.radians(t); ax_, ay_ = (th, 0.0) if axis == "x" else (0.0, th)
                        try:
                            _, cr, _ = ref_solve(fnd, blk, o, F, ax_, ay_); _, cs, na = sparse_solve(spec, half, o, F, ax_, ay_, k)
                        except ValueError:
                            errs.append(np.nan); continue
                        i = 1 if axis == "x" else 0
                        errs.append((cs[i] - cr[i]) / MM); actn.append(na)
                        if abs(t) == 4.0:
                            refcop4.append(abs(cr[i] - o[i]) / MM)
            per_pos.append({"o_mm": [o[0] / MM, o[1] / MM], "cop_rms_mm": float(np.sqrt(np.nanmean(np.square(errs)))), "failed": int(np.isnan(errs).sum()),
                            "active_mean": float(np.mean(actn)) if actn else 0.0, "ref_cop_shift_4deg_mm": float(np.mean(refcop4)) if refcop4 else float("nan"),
                            "contact_length_mm": Lc / MM if Lc == Lc else float("nan")})
        cell = per_pos[:-1]
        res["objects"][oname] = {"k_N_per_m": k, "positions": per_pos,
                                 "cop_rms_mean_mm": float(np.nanmean([p["cop_rms_mm"] for p in cell])), "cop_rms_worst_mm": float(np.nanmax([p["cop_rms_mm"] for p in cell])),
                                 "cop_rms_edge_mm": per_pos[-1]["cop_rms_mm"], "active_mean": float(np.mean([p["active_mean"] for p in cell])),
                                 "ref_cop_shift_4deg_mm": float(np.nanmean([p["ref_cop_shift_4deg_mm"] for p in cell])),
                                 "lambda": pitch / float(np.nanmean([p["contact_length_mm"] for p in cell])),
                                 "failed_conditions": int(sum(p["failed"] for p in per_pos))}
    res["wall_s"] = time.time() - t0
    return name, res


def main():
    m = morphologies()
    out = {"_meta": {"k_a_Pa_per_m": KA, "tilts_deg": TILTS, "loads_N": [2, 5], "script": "design/scripts/stay_in_touch/study2_expA_screen.py",
                     "sparse_model": "one equal-stiffness unilateral spring per collision shape (sphere: closest point; hull: deepest vertex; box: overlap corners), stiffness fitted at block-centred 0 deg 5 N"}}
    with Pool(4) as pool:
        for name, r in pool.imap_unordered(run, list(m.items())):
            out[name] = r
            b = r["objects"]["block16"]; c = r["objects"]["cube10"]
            print(f"{name:34s} feat {r['features']:4d} | block16 CoP RMS mean {b['cop_rms_mean_mm']:.2f} worst {b['cop_rms_worst_mm']:.2f} edge {b['cop_rms_edge_mm']:.2f} act {b['active_mean']:.1f} lam {b['lambda']:.2f} ref4 {b['ref_cop_shift_4deg_mm']:.2f}"
                  f" fail {b['failed_conditions']} | cube10 mean {c['cop_rms_mean_mm']:.2f} worst {c['cop_rms_worst_mm']:.2f} lam {c['lambda']:.2f} fail {c['failed_conditions']} ({r['wall_s']:.0f} s)", flush=True)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main()
