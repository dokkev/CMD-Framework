"""SiT Study 2, S2-B follow-up: when does a flat-faced object lodge in W's crest array (native CPU MuJoCo 4.1)?
The held-indenter press of calibrate_native.py (10 mm cube, 10 mm bar; F = 2, 5, 20 N), scanning the solref time
constant, multi-CCD and the start gap above the crest tops. Lodged: depth past the crest relief (0.8 mm).

    uv run python study2/w_lodging.py out.json"""
import dataclasses, json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import calibrate_native as cn

out = {}
print("obj  mccd gap_mm | depth at 20 N for timeconst 8 / 10 / 12 / 12.5 / 13 / 13.2 / 14 / 16 ms")
for oname in ("cube", "bar"):
    for mc in (False, True):
        for gap in (0.0, 0.3, 1.0):
            cn.OBJECTS[oname] = dataclasses.replace(cn.OBJECTS[oname], gap_above=gap * 1e-3)
            row = []
            for tc in (8, 10, 12, 12.5, 13, 13.2, 14, 16):
                r = cn.press("W", oname, mc, tc * 1e-3)
                dep = cn.depth_at(r, 20.0); row.append(dep)
                out[f"{oname}|mccd{int(mc)}|gap{gap:g}|tc{tc:g}"] = r
            print(f"{oname:4s} {int(mc)}    {gap:3.1f}  | " + "  ".join("LOST " if v is None else f"{v:5.2f}" for v in row), flush=True)
Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
