import json, numpy as np
from pathlib import Path
from scipy.stats import spearmanr
S3=Path('report/KiT/study3/data'); d=json.load(open(S3/'fig4_sync.json'))
rng=np.random.default_rng(0)
def boot(x,y,n=5000):
    x,y=np.array(x),np.array(y); r=[]
    for _ in range(n):
        i=rng.integers(0,len(x),len(x))
        if len(set(x[i]))>2 and len(set(y[i]))>2: r.append(spearmanr(x[i],y[i]).correlation)
    return np.nanpercentile(r,[2.5,97.5])
out={}
for key,name in (("pull","Hold"),("acquire","Acquire"),("dial","Dial"),("pivot","Pivot")):
    hdall=d['tasks'][key]['hands']
    pt=d['first32'][key] if key in ('dial','pivot') else d['tasks'][key]['hands']
    if key in ('dial','pivot'):
        f={'dial':'drake_e29z_point_first32.json','pivot':'drake_e35_point_first32.json'}[key]
        pt={r['hand']:r for r in json.load(open(S3/f))['rows']}
    hy=d['hydro'][key]
    for model,src in (('point',pt),('hydro',hy)):
        hs=[h for h in hdall if h not in('S','C') and src.get(h) and src[h].get('E') is not None]
        E=[src[h]['E'] for h in hs]
        for q in ('d_contact','d_skel'):
            X=[hdall[h][q] for h in hs]
            r=spearmanr(E,X); lo,hi=boot(E,X)
            out[(name,model,q)]=(len(hs),r.correlation,r.pvalue,lo,hi)
            print(f"{name:8s} {model:6s} {q:10s} n={len(hs):2d} rho={r.correlation:+.2f} p={r.pvalue:.3f} CI[{lo:+.2f},{hi:+.2f}]")
    hs=[h for h in hdall if h not in('S','C')]
    print(f"   ranges: d_contact {min(hdall[h]['d_contact'] for h in hs):.2f}-{max(hdall[h]['d_contact'] for h in hs):.2f}, d_skel {min(hdall[h]['d_skel'] for h in hs):.2f}-{max(hdall[h]['d_skel'] for h in hs):.2f}")
