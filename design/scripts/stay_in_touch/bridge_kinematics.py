#!/usr/bin/env python3
"""Stay in Touch, continuous contact interface: the actual relative motion of the distal pad against the proximal pad
on the reference prototype, the boundary conditions a compliant bridge between them must accept.

Reference (user, 2026-12-09: "latest prototype, pivot 8 mm, pad extension 0"): the prototype convergence run's chosen
design, ``output/linkage/config/convergence/portfolio_001/seeds.csv`` role ``balanced`` (run_004, NSGA-II seed 0;
reported in report/prototype/prototype.md §3b, commit 37a6a33). Pad extension e = 0 there means each pad ends one pivot
radius past its pin (``core/optimization/linkage/search.py``: A'' = A_x + r_A + e, B'' = B_x - r_B - e, r = 4 mm), not
zero ``app_offset_mm`` / ``bpp_offset_mm`` (1.5 and -3.4 here) and not pads ending at A and B.

Everything is in the proximal frame (x along the proximal link from O, z dorsal), from the closed four-bar
(``FourBar.solve``), every 1 deg from 0 to q_max (the pads meet). Per pose: the distal frame (B and the distal rotation),
both pads' rectangles (mount 4 mm below the link line, 4 mm thick), the face-end corners (the bridge's candidate
attachments, also moved back along each pad), the instantaneous centre of rotation, the finite-displacement pole, the
gap region between the pads' ends below the mount lines (the room a bridge may fold into), and the inextensible-arc
misfit: how far the distal attachment lands from where a circular arc of the rest length, tangent to the proximal face
and turning with the distal pad, would put it (zero misfit: pure bending accommodates the motion).

    conda run -n cmd python scripts/stay_in_touch/bridge_kinematics.py
writes output/stay_in_touch/bridge/{trajectory.json, kinematics.html}.
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT))
from core.morphology.mechanism.linkage.design import decode  # noqa: E402

SEEDS = ROOT / "output" / "linkage" / "config" / "convergence" / "portfolio_001" / "seeds.csv"
OUT = ROOT / "output" / "stay_in_touch" / "bridge"
NAMES = ["a_x_mm", "b_x_mm", "b_z_mm", "ap_x_mm", "ap_z_mm", "bp_x_mm", "bp_z_mm", "servo_tilt_deg", "bc_length_mm",
         "a_z_mm", "app_offset_mm", "bpp_offset_mm", "proximal_mount_offset_mm", "distal_mount_offset_mm"]
PIVOT_R = 4.0
PAD_H = 4.0
BACK_MM = (0.0, 2.0, 4.0, 6.0)  # attachment candidates: this far back from each pad's end, on its face


def reference() -> tuple[list[float], dict]:
    row = next(r for r in csv.DictReader(SEEDS.open()) if "balanced" in r["seed_role"].split(";"))
    return [float(row[n]) for n in NAMES], row


def rot(t: float) -> np.ndarray:
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


def main() -> int:
    x, row = reference()
    f = decode(x)
    j = f.joint
    a, ap, b0, bp0 = (np.array([p.x_mm, p.z_mm]) for p in (j.a, j.ap, j.b, j.bp))
    m_p, m_d = f.pad_offsets_mm
    p_len, d_len = float(row["proximal_support_length_mm"]), float(row["distal_support_length_mm"])
    app = f.proximal.end_mm  # A''
    d0 = f.distal.start_mm  # B'' in the distal frame (from B)
    prox_rect = np.array([[app - p_len, -m_p], [app, -m_p], [app, -m_p - PAD_H], [app - p_len, -m_p - PAD_H]])
    dist_local = np.array([[d0, -m_d], [d0 + d_len, -m_d], [d0 + d_len, -m_d - PAD_H], [d0, -m_d - PAD_H]])
    q_max = float(row["q_max_deg"])
    qs = np.arange(0.0, math.floor(q_max) + 1e-9, 1.0)
    P_face, P_mount = np.array([app, -m_p - PAD_H]), np.array([app, -m_p])
    L0 = None
    poses = []
    for qd in qs:
        p = j.solve(math.radians(qd))
        th = p.distal_rad
        B = np.array([p.b.x_mm, p.b.z_mm])
        R = rot(th)
        to_w = lambda pts: (np.atleast_2d(pts) @ R.T) + B  # distal frame -> proximal frame
        drect = to_w(dist_local)
        D_face, D_mount = drect[3], drect[0]
        if L0 is None:
            L0 = float(np.linalg.norm(D_face - P_face))
        # finite-displacement pole: the point the q = 0 -> q motion leaves fixed: p = R (p - B0) + B
        pole = np.linalg.solve(np.eye(2) - R, B - R @ b0) if qd > 0 else None
        icr = None if p.icr is None else [p.icr.x_mm, p.icr.z_mm]
        chord = float(np.linalg.norm(D_face - P_face))
        # inextensible arc of length L0 from P_face, tangent +x, turning by th (th < 0: toward -z)
        if abs(th) < 1e-9:
            arc_end = P_face + np.array([L0, 0.0])
        else:
            arc_end = P_face + L0 * np.array([math.sin(-th) / -th, -(1 - math.cos(-th)) / -th]) * np.array([1, 1])
        misfit = D_face - arc_end
        quad = np.array([P_face, P_mount, D_mount, D_face])
        xx, zz = quad[:, 0], quad[:, 1]
        area = 0.5 * float(np.dot(xx, np.roll(zz, -1)) - np.dot(zz, np.roll(xx, -1)))
        attach = {}
        for back in BACK_MM:
            pa = P_face - np.array([back, 0.0])
            da = to_w(np.array([d0 + back, -m_d - PAD_H]))[0]
            attach[f"{back:g}"] = {"prox": pa.tolist(), "dist": da.tolist(), "sep": float(np.linalg.norm(da - pa))}
        poses.append({
            "q": float(qd), "distal_rot_deg": math.degrees(th), "B": B.tolist(),
            "A": a.tolist(), "Ap": ap.tolist(), "Bp": [p.bp.x_mm, p.bp.z_mm],
            "tip": to_w(np.array([f.distal.end_mm, 0.0]))[0].tolist(),
            "prox_pad": prox_rect.tolist(), "dist_pad": drect.tolist(),
            "P_face": P_face.tolist(), "D_face": D_face.tolist(), "D_mount": D_mount.tolist(),
            "rel_dx": float(D_face[0] - poses[0]["D_face"][0]) if poses else 0.0,
            "rel_dz": float(D_face[1] - poses[0]["D_face"][1]) if poses else 0.0,
            "chord_mm": chord, "gap_area_mm2": area, "misfit_mm": misfit.tolist(),
            "misfit_norm_mm": float(np.linalg.norm(misfit)), "icr": icr,
            "pole": None if pole is None else pole.tolist(),
            "prox_tangent": [1.0, 0.0], "dist_tangent": (R @ np.array([1.0, 0.0])).tolist(),
            "attach": attach,
        })
    data = {"reference": {"source": str(SEEDS.relative_to(ROOT)), "role": "balanced", "run": row["run"],
                          "design_vector": dict(zip(NAMES, x)), "report": "report/prototype/prototype.md §3b",
                          "report_commit": "37a6a33", "pivot_radius_mm": PIVOT_R, "pad_height_mm": PAD_H,
                          "pads_mm": {"proximal": [app - p_len, app], "distal_local": [d0, d0 + d_len]},
                          "q_max_deg": q_max, "rest_gap_mm": L0},
            "poses": poses}
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "trajectory.json").write_text(json.dumps(data))
    (OUT / "kinematics.html").write_text(HTML.replace("__DATA__", json.dumps(data)))
    for qd in (0, 30, 60, 90, 120, 150):
        ps = poses[int(qd)]
        print(f"q {qd:3d}: chord {ps['chord_mm']:5.1f} mm, gap area {ps['gap_area_mm2']:6.1f} mm^2, "
              f"arc misfit {ps['misfit_norm_mm']:5.2f} mm ({ps['misfit_mm'][0]:+.2f}, {ps['misfit_mm'][1]:+.2f}), "
              f"pole {None if ps['pole'] is None else np.round(ps['pole'], 1)}, icr {np.round(ps['icr'], 1)}")
    print(f"rest gap {L0:.1f} mm; q_max {q_max:.1f}; wrote {OUT / 'kinematics.html'}")
    return 0


HTML = r"""<!doctype html><html><head><meta charset="utf-8"><title>CoDe prototype: CFL relative motion for the contact bridge</title>
<style>body{font:13px system-ui,sans-serif;margin:16px;color:#222}#row{display:flex;gap:16px;flex-wrap:wrap}
svg{border:1px solid #ddd;background:#fff}.lab{font-size:11px;fill:#555}</style></head><body>
<h3>CoDe prototype (pivot 8 mm, e = 0): actual CFL relative motion, proximal frame</h3>
<div>q = <input id="q" type="range" min="0" max="157" value="0" step="1" style="width:420px"> <b id="qv">0</b>&deg;
&nbsp; <span id="info"></span></div>
<div id="row"><svg id="geo" width="620" height="420"></svg>
<div><svg id="p1" width="380" height="200"></svg><br><svg id="p2" width="380" height="200"></svg></div></div>
<p class="lab">All geometry from FourBar.solve on the reference design (no hand-made animation). Grey: pads (mount 4 mm, 4 mm thick).
Orange: the gap region between the pad ends below the mount lines. Red: distal face-start trajectory. Blue dot: instantaneous centre;
green: finite-displacement pole; dashed: inextensible circular arc of the rest length (its end vs the actual attachment = misfit).</p>
<script>
const D=__DATA__, P=D.poses, NS="http://www.w3.org/2000/svg";
const S=6, OX=-5, OZ=25; // mm -> px
const X=x=>(x-OX)*S, Z=z=>(OZ-z)*S;
function el(t,a,p){const e=document.createElementNS(NS,t);for(const k in a)e.setAttribute(k,a[k]);p.appendChild(e);return e}
function poly(pts,a,p){return el("polygon",Object.assign({points:pts.map(v=>X(v[0])+","+Z(v[1])).join(" ")},a),p)}
function line(pts,a,p){return el("polyline",Object.assign({points:pts.map(v=>X(v[0])+","+Z(v[1])).join(" "),fill:"none"},a),p)}
function plot(svg,ys,label,unit){const W=380,H=200,m=34;svg.innerHTML="";const xs=P.map(p=>p.q);
 const lo=Math.min(...ys.flat()),hi=Math.max(...ys.flat());const sx=v=>m+(W-m-8)*v/xs[xs.length-1],sy=v=>H-24-(H-40)*(v-lo)/(hi-lo||1);
 el("line",{x1:m,y1:H-24,x2:W-8,y2:H-24,stroke:"#999"},svg);el("line",{x1:m,y1:8,x2:m,y2:H-24,stroke:"#999"},svg);
 const cols=["#c33","#36c","#393"];ys.forEach((y,i)=>line(y.map((v,k)=>[0,0]),{},svg)&&el("polyline",{points:y.map((v,k)=>sx(xs[k])+","+sy(v)).join(" "),fill:"none",stroke:cols[i],"stroke-width":1.6},svg));
 el("text",{x:m+4,y:14,class:"lab"},svg).textContent=label;el("text",{x:2,y:sy(hi)+4,class:"lab"},svg).textContent=hi.toFixed(1);
 el("text",{x:2,y:sy(lo)+4,class:"lab"},svg).textContent=lo.toFixed(1);el("text",{x:W-70,y:H-8,class:"lab"},svg).textContent="q (deg) "+unit;
 svg.cur=el("line",{x1:0,y1:8,x2:0,y2:H-24,stroke:"#000","stroke-dasharray":"3,3"},svg);svg.sx=sx}
plot(document.getElementById("p1"),[P.map(p=>p.chord_mm),P.map(p=>p.misfit_norm_mm)],"red: endpoint separation; blue: arc misfit","mm");
plot(document.getElementById("p2"),[P.map(p=>p.rel_dx),P.map(p=>p.rel_dz),P.map(p=>p.gap_area_mm2/10)],"red dx, blue dz of distal attachment (mm); green gap area/10 (mm2)","");
function draw(i){const p=P[i],g=document.getElementById("geo");g.innerHTML="";
 line([[OX,0],[100,0]],{stroke:"#eee"},g);
 poly(p.prox_pad,{fill:"#bbb",stroke:"#666"},g);poly(p.dist_pad,{fill:"#bbb",stroke:"#666"},g);
 poly([p.P_face,[p.P_face[0],p.P_face[1]+4],p.D_mount,p.D_face],{fill:"rgba(255,150,0,.35)",stroke:"#e80"},g);
 for(const [c,r] of [[p.A,4],[p.Ap,4],[p.B,4],[p.Bp,4]])el("circle",{cx:X(c[0]),cy:Z(c[1]),r:r*S,fill:"none",stroke:"#888"},g);
 line([[0,0],p.A],{stroke:"#444","stroke-width":2},g);line([p.A,p.Bp],{stroke:"#a33","stroke-width":2},g);line([p.Ap,p.B],{stroke:"#33a","stroke-width":2},g);
 line([p.B,p.tip],{stroke:"#444","stroke-width":2},g);
 line(P.slice(0,i+1).map(v=>v.D_face),{stroke:"#c33","stroke-width":1.2},g);
 const L=D.reference.rest_gap_mm,th=-p.distal_rot_deg*Math.PI/180,arc=[];for(let k=0;k<=30;k++){const s=L*k/30,t=th*k/30;arc.push(th<1e-6?[p.P_face[0]+s,p.P_face[1]]:[p.P_face[0]+L*Math.sin(t)/th,p.P_face[1]-L*(1-Math.cos(t))/th])}
 line(arc,{stroke:"#000","stroke-dasharray":"4,3"},g);
 if(p.icr)el("circle",{cx:X(p.icr[0]),cy:Z(p.icr[1]),r:4,fill:"#36c"},g);if(p.pole)el("circle",{cx:X(p.pole[0]),cy:Z(p.pole[1]),r:4,fill:"#393"},g);
 document.getElementById("qv").textContent=p.q;document.getElementById("info").textContent=
 `separation ${p.chord_mm.toFixed(1)} mm, gap area ${p.gap_area_mm2.toFixed(0)} mm², arc misfit ${p.misfit_norm_mm.toFixed(2)} mm (${p.misfit_mm.map(v=>v.toFixed(1)).join(", ")})`;
 for(const id of ["p1","p2"]){const s=document.getElementById(id);s.cur.setAttribute("x1",s.sx(p.q));s.cur.setAttribute("x2",s.sx(p.q))}}
const sl=document.getElementById("q");sl.max=P.length-1;sl.oninput=()=>draw(+sl.value);draw(0);
</script></body></html>"""

if __name__ == "__main__":
    raise SystemExit(main())
