"""SiT Study 2: does a smaller physics step remove the sliding contact loss at the walk policy's operating point?
The S2-27 slide (C, cylinder R15, 0.3 and 1 N, 30 and 100 mm/s, multi-CCD off) at dt 1/240 (training), 1/480,
1/960, 1/1920 s. Native CPU MuJoCo 4.1.

    uv run python study2/slide_timestep.py out.json"""
import dataclasses, json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import roll_slide as rs
base = rs.TRAINING; out = {"_meta": {"script": "sim/study2/slide_timestep.py"}}
print("F(N) v(mm/s) | lost at dt 1/240 / 1/480 / 1/960 / 1/1920 s")
for F in (0.3, 1.0):
    for v in (0.030, 0.100):
        row = []
        for n in (240, 480, 960, 1920):
            rs.TRAINING = dataclasses.replace(base, dt=1.0 / n); rs.SPEED = v
            r = rs.run("C", "slide", False, F); out[f"F{F:g}|v{v*1e3:g}|dt1/{n}"] = r; row.append(r["support_lost"]["fraction"])
        print(f"{F:3.1f}  {v*1e3:4.0f}     | " + "  ".join(f"{x:.2f}" for x in row), flush=True)
rs.TRAINING = base
Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
