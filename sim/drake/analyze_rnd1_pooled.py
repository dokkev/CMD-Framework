"""Random redesign check, exploratory (not pre-registered): the pre-registered tests of analyze_rnd1.py on the
existing correlation set (analyze.DESIGN, E from report/KiT/study3/data/fig4_sync.json) alone and pooled with the rnd1 sample,
point contact. Run analyze_rnd1.py first.

    uv run python analyze_rnd1_pooled.py
"""
import json, sys
import numpy as np
sys.path.insert(0, '.')
import analyze_rnd1 as R
import analyze as A
ref = json.load(open('../../report/KiT/study3/data/fig4_sync.json'))['tasks']
rnd = json.load(open('../../report/KiT/experimental/random_redesign_rnd1.json'))['hands']
out = {}
for task in ('pull', 'acquire'):
    cs = {h: v for h, v in ref[task]['hands'].items() if h in A.DESIGN}
    e1 = [cs[h]['E'] for h in cs]; c1 = [A.DESIGN[h][0] for h in cs]; s1 = [A.DESIGN[h][1] for h in cs]
    rh = {h: v for h, v in rnd.items() if task in v}
    e2 = [rh[h][task]['point']['E'] for h in rh]; c2 = [rh[h]['d_contact'] for h in rh]; s2 = [rh[h]['d_skel'] for h in rh]
    for label, (e, c, s) in (("correlation set", (e1, c1, s1)), ("pooled", (e1 + e2, c1 + c2, s1 + s2))):
        t = R.tests(e, c, s)
        out.setdefault(task, {})[label] = t
        print(f"{task:8s} {label:16s} n {t['n']:2d} rho_c {t['rho_c']:+.2f} (p1 {t['p_c_one_sided']:.4f}) CI [{t['ci_c'][0]:+.2f},{t['ci_c'][1]:+.2f}]"
              f" rho_s {t['rho_s']:+.2f} (p2 {t['p_s_two_sided']:.3f}) pc|s {t['partial_c_given_s']:+.2f} CI [{t['ci_partial_c'][0]:+.2f},{t['ci_partial_c'][1]:+.2f}]"
              f" ps|c {t['partial_s_given_c']:+.2f} CI [{t['ci_partial_s'][0]:+.2f},{t['ci_partial_s'][1]:+.2f}]")
json.dump(out, open('../../report/KiT/experimental/random_redesign_rnd1_pooled.json', 'w'), indent=1)
