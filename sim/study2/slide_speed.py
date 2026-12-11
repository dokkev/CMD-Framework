"""SiT Study 2, S2-19: sliding support loss against speed, contact count and object (see roll_slide.py).

    uv run python study2/slide_speed.py out.json"""
import sys, json
sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import roll_slide as rs
from scenes.coupon import ObjectSpec
CYL = rs.CYL; CUBE = ObjectSpec("box", (0.005,)*3, mass=0.030)
out = {}
print("pad   obj  mccd load | lost fraction at 3 / 5 / 8 / 12 / 20 / 30 mm/s   (active contacts)")
for pad in ("flat", "C", "W", "bump"):
  for oname, obj in (("cyl", CYL), ("cube", CUBE)):
    for mc in (False, True):
      for F in (1.0, 2.0):
        row = []; act = None
        for v in (0.003, 0.005, 0.008, 0.012, 0.020, 0.030):
            rs.SPEED = v; rs.CYL = obj
            r = rs.run(pad, "slide", mc, F); row.append(r["support_lost"]["fraction"]); act = r["active_contacts"]["mean"]
            out[f"{pad}|{oname}|mccd{int(mc)}|F{F:g}|v{v*1e3:g}"] = r
        print(f"{pad:5s} {oname:4s} {int(mc)}    {F:g}  | " + "  ".join(f"{x:.2f}" for x in row) + f"   ({act:.1f})", flush=True)
json.dump(out, open(sys.argv[1], "w"), indent=1)
