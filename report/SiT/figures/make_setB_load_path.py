import json, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
ink, muted = "#1f2937", "#6b7280"
lp = json.load(open("report/SiT/data/setB_load_path.json")); dp = json.load(open("report/SiT/data/setB_depth_support.json"))
runs = [("cyl15", "grasp cycle, cylinder Ø30"), ("cyl10", "grasp cycle, cylinder Ø20"), ("down10_cyl15", "tips down, cylinder Ø30"), ("pinch_cyl15", "pinch, cylinder Ø30"), ("pinch_cyl10", "pinch, cylinder Ø20"), ("squeeze_cyl10", "squeeze, cylinder Ø20"),
        ("bar10", "bar 10 mm over the joint"), ("bar10edge", "bar 10 mm on its edge"), ("bar20", "bar 20 mm over the joint"), ("squeeze_bar10", "squeeze, bar 10 mm"), ("squeeze_bar20", "squeeze, bar 20 mm"), ("up10_cyl10", "tips up, cylinder Ø20 (rolls to the MCP)")]
H = [("V1B", "pad-void-pad", "#b45309", "s"), ("V1RB", "pad-rigid-pad", "#6b7280", "^"), ("V1CB", "pad-pad-pad (continuous)", "#1d4ed8", "o")]
panels = [("Loaded time shared between a pad and a rigid part", lambda k, h: lp[f"{k}_{h}"]["mixed_steps"]), ("Normal impulse carried by rigid parts", lambda k, h: lp[f"{k}_{h}"]["off_interface_impulse"]), ("Episodes with rigid overlap over 0.5 mm", lambda k, h: dp[f"{k}_{h}"]["rigid_gt0.5"])]
fig, axs = plt.subplots(1, 3, figsize=(14.5, 6.2), sharey=True)
for ax, (title, fn) in zip(axs, panels):
    for i, (k, n) in enumerate(runs):
        y = len(runs) - 1 - i; vals = [100 * fn(k, h) for h, *_ in H]
        ax.plot([min(vals), max(vals)], [y, y], color="#d1d5db", lw=1.5, zorder=1)
        for (h, lab, col, mk), v in zip(H, vals):
            ax.scatter(v, y, s=70, color=col, marker=mk, edgecolors="white", linewidths=1.5, zorder=3, label=lab if i == 0 else None)
    ax.axhline(0.5, color=muted, lw=0.8, ls=":"); ax.set_xlim(-4, 104); ax.set_title(title, loc="left", fontsize=10.5, color=ink)
    ax.set_xlabel("%", fontsize=9, color=muted); ax.tick_params(labelsize=8, colors=muted); ax.grid(axis="x", color="#e5e7eb", lw=0.6); ax.set_axisbelow(True)
    for s_ in ("top", "right", "left"): ax.spines[s_].set_visible(False)
    ax.tick_params(axis="y", length=0)
axs[0].set_yticks(range(len(runs))); axs[0].set_yticklabels([n for _, n in runs][::-1], fontsize=9, color=ink)
axs[0].legend(loc="lower right", bbox_to_anchor=(1.0, 0.10), frameon=False, fontsize=9)
fig.suptitle("Where the object's load goes on three joint surfaces (CoDe v1 hand set B, scripted motions, 64 episodes per point, MuJoCo-Warp point contact)", x=0.01, ha="left", fontsize=11.5, color=ink)
fig.tight_layout(rect=(0, 0, 1, 0.95)); fig.savefig(sys.argv[1], dpi=150); print("saved")
