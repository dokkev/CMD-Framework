"""Track A7 table from contact_count.json: per profile, case and stiffness, the point-contact depth RMS against the
hydroelastic reference over the loads with a valid contact, the contact counts there, and the loads that failed:
L lost (non-finite), N no contact left (the object fell through pad and backing), T through the pad (backing contact
or depth > 4 mm), K tipped (block or cylinder tilted > 10 deg; the along-cylinder's initial 90 deg yaw removed).
Spheres roll, so their rotation is not a failure."""
import json, os, numpy as np
d = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "contact_count.json")))
profs=["flat (box)","dome 0.5x0.5","dome 1x1","transverse 1","transverse 3","longitudinal 1","rounded flat (ellipse 6)","half-ellipse (ellipse 4)"]
cases=["sphere centre","sphere off-centre 6 mm","cylinder across","cylinder along","flat block"]
def cls(p,c):
    if p.get('lost') or not np.isfinite(p.get('z_mm',np.nan)): return 'L'   # lost (non-finite)
    if p['contacts']==0: return 'N'                                         # no contact left
    if p['backing_contacts']>0 or p['depth_mm']>4.0: return 'T'             # through the pad
    if 'sphere' not in c:
        tilt=abs(p['tilt_deg']-90) if c=='cylinder along' else p['tilt_deg']
        if tilt>10: return 'K'                                              # tipped
    return 'ok'
out={}
for kf in ['1','0.5','2']:
  for pr in profs:
    for c in cases:
      pt=d[f'{pr}|{c}|ke{kf}']; hy=d[f'{pr}|{c}|hydro']
      key='depth_at_position_mm' if 'off' in c else 'depth_mm'
      errs=[];fails=[];ncs=[]
      for a,b in zip(pt,hy):
        k=cls(a,c)
        if k!='ok': fails.append(f"{a['F']:g}{k}"); continue
        if b.get('lost'): continue
        errs.append(a[key]-b[key]); ncs.append(a['contacts'])
      out[(kf,pr,c)]=(float(np.sqrt(np.mean(np.square(errs)))) if errs else None, sorted(set(ncs)), fails, len(pt))
if __name__=='__main__':
  for kf in ['1','0.5','2']:
    print('==== ke x',kf)
    for pr in profs:
      cells=[]
      for c in cases:
        r,n,f,_=out[(kf,pr,c)]
        cells.append(f"{'  - ' if r is None else f'{r:4.2f}'} n{'/'.join(map(str,n))} {','.join(f)}")
      print(f"{pr:26s} | "+" | ".join(cells))
