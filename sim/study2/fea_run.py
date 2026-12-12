"""SiT Study 2 Experiment F: run FEA reference cases (``fea_core``) and append them to a JSON file.

Key: fea|<pad>|<obj>|<axis>|F<F>|<tilt>|E<E/E0>|nu<nu>|h<h>|k<kappa>|xy<x>,<y>  ->  S2-36 measurands of that case.
A sweep shares one mesh and warm-starts tilt to tilt (frictionless elastic equilibrium: path-independent).

    uv run python study2/fea_run.py out.json --pads=F,W --objs=block16 --loads=2,5 --axes=x,y --tilts=s236 \
        [--h=0.5] [--nz=6] [--E=1] [--nu=0.45] [--kappa=100] [--xy=0,0] [--fields=out.npz]
"""

import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent)); sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401
import fea_core as fc  # noqa: E402

E0 = 2.94e5
S236 = (0.0, 0.25, 0.5, 1.0, 2.0, 4.0, -0.25, -0.5, -1.0, -2.0, -4.0)


def arg(name, default):
    return next((a.split("=", 1)[1] for a in sys.argv if a.startswith(f"--{name}=")), default)


def main():
    path = Path(sys.argv[1])
    pads = arg("pads", "F").split(","); objs = arg("objs", "block16").split(",")
    loads = [float(v) for v in arg("loads", "5").split(",")]; axes = arg("axes", "x").split(",")
    t = arg("tilts", "s236"); tilts = S236 if t == "s236" else tuple(float(v) for v in t.split(","))
    h = float(arg("h", "0.5")); nz = int(arg("nz", "6")); Er = float(arg("E", "1")); nu = float(arg("nu", "0.45"))
    kap = float(arg("kappa", "100")); xy = tuple(float(v) for v in arg("xy", "0,0").split(","))
    fields = arg("fields", None); keep = {}
    fine = tuple(float(v) for v in arg("fine", "").split(",")) if arg("fine", "") else None  # fine-mesh half extents [mm]
    for p in pads:
        for o in objs:
            press = None
            for F in loads:
                for ax in (axes if o in ("block16", "cube10", "bar10") else ["x"]):
                    tl = tilts if o in ("block16", "cube10") else (0.0,)
                    c = fc.Case(p, o, F, ax, 0.0, Er * E0, nu, h, nz, kap, xy, fine_half_mm=fine)
                    if press is not None:
                        press.zc = None  # re-ramp from the touching pose for each load/axis (same mesh)
                        press.x = press.x0.copy()
                    meta, rows, press = fc.press_case(c, tl, press)
                    prev = json.loads(path.read_text()) if path.exists() else {}
                    for r in rows:
                        key = f"fea|{p}|{o}|{ax}|F{F:g}|{r['tilt_deg']:g}|E{Er:g}|nu{nu:g}|h{h:g}|k{kap:g}|xy{xy[0]:g},{xy[1]:g}"
                        prev[key] = {**r, "mesh_nodes": meta["n_nodes"], "mesh_tets": meta["n_tets"], "solid_volume_mm3": meta["solid_volume_mm3"]}
                    prev.setdefault("_meta", {}).update({"solver": "sim/study2/fea_core.py (static Neo-Hookean, linear tets, frictionless penalty)",
                                                         "E0_Pa": E0, "E0_source": "assumed LUMO-like silicone (sim/drake/two_pad_fem.py), not measured",
                                                         "reference_point": [0, 0, 0], "measurands": "core.contact_mechanics.wrench"})
                    path.write_text(json.dumps(prev, indent=1, default=float))
                    print(p, o, F, ax, f"{meta['wall_s']:.0f}s", [round(r.get("cop_vertical_mm", [np.nan, np.nan])[1 if ax == "x" else 0], 3) for r in rows], flush=True)
                    if fields:
                        keep[f"{p}|{o}|{ax}|F{F:g}"] = {"pts_mm": press.x[press.top] / fc.MM, "area_mm2": press.Atop / fc.MM ** 2,
                                                       "shape": np.array(press.m["shape"])}
    if fields:
        np.savez_compressed(fields, **{f"{k}|{n}": v for k, d in keep.items() for n, v in d.items()})


if __name__ == "__main__":
    t0 = time.time(); main(); print(f"done {time.time() - t0:.0f}s")
