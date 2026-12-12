"""SiT Study 2 <- Study 3: the S2-18 slide at the operating points the C-pad walk policy slides at (S3-1: slip 5-100
mm/s, normal force median 0.3 N = the cylinder's weight, p90 3.3-5.9 N). Cylinder R15 70 mm 30 g, velocity drive,
native CPU MuJoCo 4.1, training contact model; pads C, F, W, bump; multi-CCD off and on.

    uv run python study2/slide_operating.py out.json"""
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import roll_slide as rs

out = {"_meta": {"script": "sim/study2/slide_operating.py", "source": "report/SiT/data/study3_pilot_V1ECm0s20.json"}}
print("pad  mccd  F(N) | support lost at 10 / 30 / 100 mm/s | drive/F at 10 / 30 / 100")
for p in ("C", "F", "W", "bump"):
    for mc in (False, True):
        for F in (0.3, 1.0, 3.5):
            row = []
            for v in (0.010, 0.030, 0.100):
                rs.SPEED = v
                r = rs.run(p, "slide", mc, F); out[f"{p}|mccd{int(mc)}|F{F:g}|v{v*1e3:g}"] = r; row.append(r)
            print(f"{p:5s} {int(mc)}   {F:3.1f} | " + "  ".join(f"{r['support_lost']['fraction']:.2f}" for r in row)
                  + " | " + "  ".join(f"{r['mu_effective']:.2f}" for r in row), flush=True)
Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
