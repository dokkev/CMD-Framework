"""Threshold view of E vs the contact and skeleton changes: correlation set + rnd1 + rnd2 (Drake, 7 mm, point)."""
import json
import numpy as np
from scipy.stats import mannwhitneyu

def roc_auc_score(y, score):
    y=np.asarray(y); score=np.asarray(score)
    return mannwhitneyu(score[y==1], score[y==0]).statistic/((y==1).sum()*(y==0).sum())
fs = json.load(open('report/KiT/study3/data/fig4_sync.json'))['tasks']
r1 = json.load(open('report/KiT/experimental/random_redesign_rnd1.json'))['hands']
r2 = json.load(open('report/KiT/experimental/random_redesign_rnd2.json'))['hands']
for task in ('pull', 'acquire'):
    rows = []
    for h, v in fs[task]['hands'].items():
        if v.get('E') is not None:
            rows.append(('set' if h not in ('C', 'S', 'U') else h, v['d_contact'], v['d_skel'], v['E']))
    for tag, src in (('rnd1', r1), ('rnd2', r2)):
        for h, v in src.items():
            e = v.get(task, {}).get('point', {}).get('E')
            if e is not None:
                rows.append((tag, v['d_contact'], v['d_skel'], e))
    rows.sort(key=lambda r: r[1])
    dc = np.array([r[1] for r in rows]); ds = np.array([r[2] for r in rows]); E = np.array([r[3] for r in rows])
    print(f'== {task}: n={len(rows)}')
    for lo, hi in ((0, 1.5), (1.5, 2.5), (2.5, 4), (4, 11)):
        m = (dc >= lo) & (dc < hi)
        if m.any():
            print(f'  Dc [{lo},{hi}) n={m.sum():2d} median E={100*np.median(E[m]):5.0f}%  E<25%: {np.mean(E[m]<0.25)*100:3.0f}%')
    for thr in (0.15, 0.25):
        y = (E < thr).astype(int)
        if 0 < y.sum() < len(y):
            print(f'  AUC(E<{int(thr*100)}%): Dc {roc_auc_score(y, -dc):.2f}   Ds {roc_auc_score(y, -ds):.2f}')
    print('  lowest-Dc hands:', [(r[0], round(r[1], 2), round(100*r[3])) for r in rows[:8]])
