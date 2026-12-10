"""Stay in Touch: CoDe v1 index finger side view from its export (servo shaft, driver, coupler, pins, pads) at 0/60/120 deg.

    PYTHONPATH=. uv run python plot_code_v1.py
"""
import json, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import hand_section as H
P="../../design/output/stay_in_touch/hand/sit_hand_p8e0.json"
d=json.load(open(P)); vis=[v for v in d.get("visuals",[]) if v.get("servo","").startswith("index") ]
print([ (v["servo"], v["body"], [round(x*1e3,1) for x in v["position"]]) for v in vis])
f=H.finger(P)
V1=json.load(open("../isaaclab/logs/stay_in_touch/hands/code_v1.json"))["code_v1"]["sagitta_mm"]
SAG={"driver_link":V1["coupler_a_bp"],"servo_link":V1["driver_ap_b"]}
def arc(s,e,sag,n=24):
    t=np.linspace(0,1,n+1); ch=e-s; L=np.linalg.norm(ch)
    if abs(sag)<1e-9: return s+np.outer(t,ch)
    left=np.array([-ch[1],ch[0]])/L; r=(L**2/4+sag**2)/(2*abs(sag)); c=(s+e)/2+left*(sag-np.copysign(r,sag))
    a0=np.arctan2(*(s-c)[::-1]); a1=np.arctan2(*(e-c)[::-1]); sw=(a1-a0+np.pi)%(2*np.pi)-np.pi
    ang=a0+sw*t; return c+r*np.stack([np.cos(ang),np.sin(ang)],1)
fig,axs=plt.subplots(1,3,figsize=(15,5))
for ax,q in zip(axs,(0,60,120)):
    T=H.transforms(q,P); C={}
    for bn,(p0,p1,r) in f["caps"].items():
        R,t=T[bn]; C[bn]=(R@p0+t,R@p1+t)
    for bn,(c,hx,hz) in f["pads"].items():
        R,t=T[bn]; q4=H.rect(c,hx,hz)@R.T+t; ax.fill(*np.vstack([q4,q4[:1]]).T,color="#4a9ee0",alpha=.7)
    col={"proximal":"#888","distal":"#888","servo_link":"#d62728","driver_link":"#1f77b4"}
    lab={"proximal":"proximal phalanx","distal":"distal phalanx","servo_link":"driver link (export servo_link, A'-B): turned by the PIP servo","driver_link":"coupler (export driver_link, A-B')"}
    for bn,(a,b) in C.items():
        if bn in SAG:  # the bar as built: the arc of the optimization's sagitta, posed with its link
            R,t=T[bn]; p0,p1,_=f["caps"][bn]
            pts=arc(p0,p1,SAG[bn])@R.T+t
            ax.plot(pts[:,0],pts[:,1],color=col[bn],lw=5,label=(lab[bn]+f", bow {SAG[bn]:+.0f} mm") if q==0 else None)
        else:
            ax.plot([a[0],b[0]],[a[1],b[1]],color=col[bn],lw=2,label=lab[bn] if q==0 else None)
    S=f["S"]; ax.plot(*S,"ks",ms=10,label="PIP servo shaft (A')" if q==0 else None)
    A=f["A"]; ax.plot(*A,"ko",mfc="w",ms=8,label="pin A (proximal)" if q==0 else None)
    for name,pt in (("B",C["servo_link"][1]),("B'",C["driver_link"][1])): ax.plot(*pt,"ko",mfc="w",ms=8); ax.annotate(name,pt,xytext=(4,4),textcoords="offset points")
    ax.annotate("A'",S,xytext=(4,6),textcoords="offset points"); ax.annotate("A",A,xytext=(-12,-12),textcoords="offset points")
    ax.set_aspect("equal"); ax.set_title(f"PIP {q} deg"); ax.invert_yaxis()
    ax.set_xlim(30,135); ax.set_ylim(40,-60) if q==120 else ax.set_ylim(30,-25)
axs[0].legend(fontsize=7,loc="lower left")
fig.suptitle("CoDe v1 index finger (x-z, hand frame; pads and object side up, dorsal down): which link the PIP servo turns")
out="/home/dk/workspace/cmd_framework/report/stay_in_touch/figures/code_v1_kinematics.png"; fig.savefig(out,dpi=110,bbox_inches="tight"); print(out)
