"""SiT Study 2, S2-19: one-variable ablation of the sliding hop on the flat box (printed only).

    uv run python study2/slide_ablation.py"""
import dataclasses, sys
sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import roll_slide as rs
from scenes.coupon import ObjectSpec
base = rs.TRAINING
def go(label, **kw):
    speed = kw.pop("speed", 0.020); obj = kw.pop("obj", None)
    rs.SPEED = speed
    if obj: rs.CYL = obj
    rs.TRAINING = dataclasses.replace(base, **kw)
    r = rs.run("flat", "slide", False, 1.0)
    print(f"{label:34s} pen range {r['penetration_mm']['range']:.3f} mm  lost {r['support_lost']['fraction']:.2f}  Fn std {r['normal_N']['std']:.2f}  mu_eff {r['mu_effective']:.2f}  act {r['active_contacts']['mean']:.1f}")
    rs.TRAINING = base; rs.SPEED = 0.020; rs.CYL = ObjectSpec("cylinder", (0.015, 0.035), mass=0.030)
go("reference (20 mm/s, mu 1.3)")
for v in (0.002, 0.005, 0.05): go(f"speed {v*1e3:g} mm/s", speed=v)
for mu in (0.3, 0.6): go(f"pad mu {mu}", pad_mu=mu)
for ir in (1.0, 10.0, 100.0): go(f"impratio {ir:g}", impratio=ir)
go("pyramidal cone", cone="pyramidal")
go("condim 3", condim_pad_object=3)
go("dt 1/1000", dt=1/1000)
go("solref 0.004 s", timeconst_s=0.004)
go("cube 10 mm", obj=ObjectSpec("box", (0.005,)*3, mass=0.030))
