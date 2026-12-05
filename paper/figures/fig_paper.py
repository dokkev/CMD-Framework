"""Figs. 2-4 and Table I of the RSS 2027 extended abstract, from the evaluator and the raw study data (PNG only).

    conda run -n cmd python paper/figures/fig_paper.py [fig2|fig3|fig4|fig5|protocols|table|all]

Figure plan (user, 2026-11-24): physical meaning first; no trend lines, Pareto fronts or statistics in the figures.
  Fig. 2  kinematic principle (Study 0): (a) clearance set by the pole, (b) achievable poles, (c) motion seen from
          the skeleton frame and from the contact frame. (a) and (c) are schematics from the closed-form model.
  Fig. 3  design validation (Studies 1, 2): (a) optimized geometry at 120 deg, 7 mm (evaluator) and coverage dots;
          (b) reference and redesign paths at 120 deg, 3 -> 7 mm, and contact-deviation dots with the fixed-axis value.
  Fig. 4  scientific validation (Study 3): four Drake tasks (power-grasp hold, grasp acquisition, fingertip dial, box
          pivot): the task, the three morphologies' (CoDe, Skeleton, Coverage) response minus O's, the bias in
          the friction effect, and each task's error E for each with point and hydroelastic contact.
  Table I contact-model robustness (CoDe, Skeleton and Coverage errors), written as LaTeX to sections/table_robust.tex.
Colours: CFL / R blue, 2R-remote / U amber, 2R-DD / reference grey, RCJ teal, pole purple.
"""
import csv
import json
import os
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Polygon, Circle, FancyArrowPatch, Rectangle  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "paper" / "figures"), str(ROOT / "design"), str(ROOT / "design" / "scripts" / "study"),
                str(ROOT / "design" / "scripts" / "study" / "study2_morphology_adaptation")]
from pngout import save_rgb  # noqa: E402

MS = ROOT.parent / "ContactCentricDesign-RSS2027"
DEST = MS / "figures"
OUT = ROOT / "design" / "output" / "study"
S3 = ROOT / "report" / "study3" / "data"
W = 7.16
INK, INK2, LIGHT = "#111111", "#55534f", "#d9d9d6"
# figures4papers house palette: method blue, comparator warm red, reference grey (paper/SSoT.md §6.1)
BLUE, AMBER, GREY, TEAL, PURPLE = "#0F4D92", "#B64342", "#767676", "#42949E", "#9A4D8E"
# display names without acronyms (v42 editing pass): servo at the joint, servo remote, rolling contact joint
ARCH = {"2r_dd": ("At-joint", GREY, "^"), "2r_remote": ("Remote", AMBER, "s"), "rcj": ("RCJ", TEAL, "D"),
        "cfl": ("CFL (ours)", BLUE, "o")}  # the crossed four-bar linkage; CoDe names the design method (user, 2026-11-28)
S1NAME = {"2r_dd": "2R-DD", "2r_remote": "2R-remote", "rcj": "RCJ", "cfl": "CFL"}
LF = 90.0

from pngout import register_fonts, save_figure  # noqa: E402
register_fonts()
# Helvetica Light for text; Nimbus Sans (Helvetica metrics) for bold and math italic, which the Light cut lacks
plt.rcParams.update({"font.family": "sans-serif", "font.sans-serif": ["Helvetica Light", "Nimbus Sans", "DejaVu Sans"],
                     "mathtext.fontset": "custom", "mathtext.rm": "Helvetica Light", "mathtext.it": "Nimbus Sans:italic",
                     "mathtext.bf": "Nimbus Sans:bold", "font.size": 7, "font.weight": "light", "axes.linewidth": 0.6,
                     "xtick.major.width": 0.6, "ytick.major.width": 0.6, "xtick.major.size": 2,
                     "ytick.major.size": 2, "axes.labelsize": 7, "xtick.labelsize": 6.3, "ytick.labelsize": 6.3})


def rows(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def clean(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)


def label(fig, x, y, text, h, ha="left"):
    fig.text(x / W, y / h, text, fontsize=7.5, fontweight="bold", family="Nimbus Sans", va="top", ha=ha)


def rot(points, q, c):
    """Flexion by q (rad, palmar = clockwise) about c."""
    cq, sq = np.cos(q), np.sin(q)
    R = np.array([[cq, sq], [-sq, cq]])
    return (np.asarray(points, float) - c) @ R.T + c


# ------------------------------------------------------------------------------------------------------------ Fig. 2
def clearance_scene(ax, z, t=7.0, q=np.radians(90), L=30.0, title=""):
    """Two phalanges with pads of depth t; the pole z below the link line; the gap the pads need so that the distal
    pad, flexed by q about the pole, just meets the proximal one: G = 2 (t - z)_+ tan(q/2)."""
    s = max(t - z, 0.0) * np.tan(q / 2)
    P = np.array([0.0, -z])
    ax.plot([-L - 3, 0], [0, 0], color=INK2, lw=1.6, solid_capstyle="round")
    ax.add_patch(Polygon([[-L, 0], [-s, 0], [-s, -t], [-L, -t]], fc="#c9d9f2", ec=BLUE, lw=0.6))
    dist_link, dist_pad = [[0, 0], [L + 3, 0]], [[s, 0], [L, 0], [L, -t], [s, -t]]
    ax.plot(*np.array(dist_link).T, color=INK2, lw=1.6, alpha=0.25, solid_capstyle="round")
    ax.add_patch(Polygon(dist_pad, fc="#c9d9f2", ec=BLUE, lw=0.6, alpha=0.35))
    ax.plot(*rot(dist_link, q, P).T, color=INK2, lw=1.6, solid_capstyle="round")
    ax.add_patch(Polygon(rot(dist_pad, q, P), fc="#c9d9f2", ec=BLUE, lw=0.6))
    ax.plot(*P, marker="o", ms=4.2, color=PURPLE, mec="white", mew=0.4, zorder=6)
    if s > 0.2:
        for x in (-s, s):
            ax.plot([x, x], [-t, 3.0], color=INK, lw=0.4, ls=(0, (1, 1)))
        ax.annotate("", xy=(-s, 3.0), xytext=(s, 3.0),
                    arrowprops=dict(arrowstyle="<|-|>", lw=0.6, color=INK, mutation_scale=4, shrinkA=0, shrinkB=0))
        ax.text(s + 1.5, 3.0, f"gap {2 * s:.0f} mm", fontsize=6.2, ha="left", va="center")
    else:
        ax.text(1.5, 3.0, "no gap", fontsize=6.2, ha="left", va="center")
    ax.set_xlim(-L - 4, L * 0.9); ax.set_ylim(-L - 2, 7); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title(title, fontsize=6.6, pad=1)


def pole_shift_scene(ax, q=np.radians(120), L=28.0, t0=6.0, t1=10.0):
    """Closed-form geometry in the proximal contact frame (proximal contact face on y = 0): a reference finger whose
    contact faces lie t0 below its link line and a redesign for a thicker pad that keeps the links and the joint, so
    its faces lie t1 below. Relative to the contact face the joint has moved by dp = t1 - t0; the distal contact
    point (L, 0) at extension lands dc apart after flexing by q, |dc| = 2 sin(q/2) |dp|."""
    P0, P1 = np.array([0.0, t0]), np.array([0.0, t1])
    c0 = np.array([L, 0.0])
    c_ref, c_red = rot([c0], q, P0)[0], rot([c0], q, P1)[0]
    # proximal phalanx: the thick pad (redesign) and the reference link line
    ax.add_patch(Polygon([[-30, 0], [-3, 0], [-3, t1], [-30, t1]], fc="#F6CFCB", ec=AMBER, lw=0.5, zorder=1))
    ax.plot([-31, 0], [t1, t1], color=INK2, lw=1.5, solid_capstyle="round", zorder=2)
    ax.plot([-31, 0], [t0, t0], color=GREY, lw=1.0, ls=(0, (2.4, 1.4)), zorder=2)
    ax.plot([-31, 0], [0, 0], color=BLUE, lw=0.8, zorder=2)
    ax.text(-30, -1.2, "proximal contact face (frame)", fontsize=5.6, color=BLUE, va="top")
    # the distal contact point's path from 0 to q about each pole
    qs = np.linspace(0, q, 60)
    for P, col, ls, lw in ((P0, GREY, (0, (2.4, 1.4)), 1.0), (P1, AMBER, "-", 1.4)):
        arc = np.array([rot([c0], qq, P)[0] for qq in qs])
        ax.plot(*arc.T, color=col, lw=lw, ls=ls, zorder=3)
    ax.text(-30, t0 + 0.6, "reference link line", fontsize=5.4, color=GREY, va="bottom")
    ax.text(-30, t1 + 0.6, "link line, 4 mm thicker pad (joint kept)", fontsize=5.4, color=INK2, va="bottom")
    # poles and their shift
    ax.add_patch(FancyArrowPatch(P0, P1, arrowstyle="-|>", mutation_scale=6, lw=0.9, color=PURPLE, zorder=6))
    ax.plot(*P0, marker="o", ms=4.0, mfc="white", mec=PURPLE, mew=0.9, zorder=7)
    ax.plot(*P1, marker="o", ms=4.0, color=PURPLE, mec="white", mew=0.4, zorder=7)
    ax.text(1.5, (t0 + t1) / 2, "$\\Delta\\mathbf{p}$", fontsize=7, color=PURPLE, va="center")
    ax.text(1.5, t0 - 1.6, "keep it here: $\\Delta\\mathbf{c}=0$", fontsize=5.6, color=PURPLE, va="top")
    # contact points and their shift
    ax.plot(*c0, marker="o", ms=3.0, color=INK, zorder=5)
    ax.plot(*c_ref, marker="o", ms=3.0, color=GREY, zorder=5)
    ax.plot(*c_red, marker="o", ms=3.0, color=AMBER, zorder=5)
    ax.add_patch(FancyArrowPatch(c_ref, c_red, arrowstyle="-|>", mutation_scale=6, lw=0.9, color=INK, zorder=6))
    mid = (c_ref + c_red) / 2
    ax.text(mid[0] + 1.2, mid[1] - 0.5, "$\\Delta\\mathbf{c}$", fontsize=7, color=INK, va="center")
    ax.text(L - 1, -1.2, "contact point, $q=0$", fontsize=5.6, color=INK2, ha="right", va="top")
    ax.text(-30, -30.5, "$\\|\\Delta\\mathbf{c}(q)\\| = 2\\sin\\frac{q}{2}\\,\\|\\Delta\\mathbf{p}\\|$",
            fontsize=7.4, va="bottom")
    ax.set_xlim(-32, 31); ax.set_ylim(-31, 14); ax.set_aspect("equal"); ax.axis("off")


def clearance_row(ax, z, t=7.0, q=np.radians(120), L=16.0):
    """One finger end for Fig. 2(a): proximal link and pad, the distal pad extended (dashed ghost) and flexed by q
    about the pole z below the link line, with the gap G = 2 (t - z)_+ tan(q/2) the pads need."""
    s = max(t - z, 0.0) * np.tan(q / 2)
    P = np.array([s / 2 if z < t else 0.0, -z]) if False else np.array([0.0, -z])
    ax.plot([-L - 2, -s / 2 if z < t else 0], [0, 0], color=GREY, lw=1.8, solid_capstyle="butt")
    ax.add_patch(Polygon([[-L, 0], [-s / 2, 0], [-s / 2, -t], [-L, -t]], fc="#d6e4f5", ec=BLUE, lw=0.7))
    ghost = [[s / 2, 0], [s / 2 + L - 2, 0], [s / 2 + L - 2, -t], [s / 2, -t]]
    ax.add_patch(Polygon(ghost, fc="none", ec="#a8a8a6", lw=0.6, ls=(0, (2, 1.2))))
    ax.plot([-s / 2, s / 2 + L], [0, 0], color="#a8a8a6", lw=0.5, ls=(0, (1, 1)))
    P = np.array([0.0, -z])
    flexed = rot(ghost, q, P)
    ax.add_patch(Polygon(flexed, fc="#d6e4f5", ec=BLUE, lw=0.7))
    ax.plot(*rot([[s / 2, 0], [s / 2 + L - 1, 0]], q, P).T, color=GREY, lw=1.8, solid_capstyle="butt")
    ax.plot(*P, marker="o", ms=4.2, color=PURPLE, mec="white", mew=0.4, zorder=6)
    ax.text(P[0] + 1.2, P[1] - 0.4, "$P$", fontsize=6.6, color=PURPLE, va="top", style="italic")
    if s > 0.2:
        ax.annotate("", xy=(-s / 2, 3.0), xytext=(s / 2, 3.0),
                    arrowprops=dict(arrowstyle="<|-|>", lw=0.6, color=INK, mutation_scale=4, shrinkA=0, shrinkB=0))
        for x in (-s / 2, s / 2):
            ax.plot([x, x], [0, 3.6], color=INK, lw=0.4)
        ax.text(0, 4.2, f"$G={2 * s:.1f}$ mm", fontsize=6.6, ha="center", va="bottom")
    else:
        ax.text(0, 4.2, "$G=0$", fontsize=6.6, ha="center", va="bottom", color=BLUE)
    ax.set_xlim(-L - 3, L + 14); ax.set_ylim(-L - 6, 9); ax.set_aspect("equal"); ax.axis("off")


SERVO_DEPTH = 5.3  # mm below the link line: the 2R-DD pad mount (its 3 mm pad's face is 8.3 mm deep, Study 1, 120 deg)


def line_cross(p1, p2, p3, p4):
    """Intersection of the lines p1-p2 and p3-p4."""
    d1, d2 = np.subtract(p2, p1), np.subtract(p4, p3)
    t = np.cross(np.subtract(p3, p1), d2) / np.cross(d1, d2)
    return np.asarray(p1) + t * d1


def flexed_pair(ax, z, t=7.0, q=np.radians(120), Lp=30.0, colour=BLUE, servo=False, remote=False, linkage=False):
    """Both phalanges' pads at flexion q about a pole z below the link line, the phalanx (link) length Lp fixed on
    each side of the joint: each pad keeps Lp - (t - z)_+ tan(q/2); the part lost to the joint is hatched."""
    m = SERVO_DEPTH if servo else 0.0  # pads mount below the servo body
    s = max(t + m - z, 0.0) * np.tan(q / 2)
    P = np.array([0.0, -z])
    ax.plot([-Lp, 0], [0, 0], color=GREY, lw=1.8, solid_capstyle="butt", zorder=3)
    if servo:
        from matplotlib.patches import FancyBboxPatch
        ax.add_patch(FancyBboxPatch((-14, -m), 20, m + 9, boxstyle="round,pad=0,rounding_size=2.5", fc="#bdbdbb",
                                    ec="#6b6b69", lw=0.6, zorder=5))
        ax.text(-8, 2.5, "servo", fontsize=5.0, color="white", ha="center", va="center", zorder=6)
    if remote:  # the servo on the proximal phalanx, clear of the joint and the pads
        from matplotlib.patches import FancyBboxPatch
        ax.add_patch(FancyBboxPatch((-31, 0.6), 15, 8, boxstyle="round,pad=0,rounding_size=2.0", fc="#bdbdbb",
                                    ec="#6b6b69", lw=0.6, zorder=5))
        ax.text(-23.5, 4.6, "servo", fontsize=5.0, color="white", ha="center", va="center", zorder=6)
    ax.add_patch(Polygon([[-Lp, -m], [-s, -m], [-s, -m - t], [-Lp, -m - t]], fc="#d6e4f5", ec=colour, lw=0.7,
                         zorder=2))
    dist_pad = [[s, -m], [Lp, -m], [Lp, -m - t], [s, -m - t]]
    ax.add_patch(Polygon(rot(dist_pad, q, P), fc="#d6e4f5", ec=colour, lw=0.7, zorder=2))
    ax.plot(*rot([[0, 0], [Lp, 0]], q, P).T, color=GREY, lw=1.8, solid_capstyle="butt", zorder=3)
    if s > 0.2:
        for poly in ([[-s, -m], [0, -m], [0, -m - t], [-s, -m - t]],
                     rot([[0, -m], [s, -m], [s, -m - t], [0, -m - t]], q, P)):
            ax.add_patch(Polygon(poly, fc="none", ec="#c0392b", lw=0.4, hatch="//////", zorder=4))
    if linkage:  # crossed four-bar: proximal pivots on the link, distal pivots on the distal link, crossing at P
        A1, A2 = np.array([-12.0, 5.0]), np.array([-3.0, 5.0])
        ax.add_patch(Polygon([[-14, 0], [-1, 0], [-3, 6], [-12, 6]], fc="#e3e3e1", ec="#8c8c8c", lw=0.5, zorder=4))
        d0, d1 = rot([[0, 0], [Lp, 0]], q, P)
        B1, B2 = line_cross(A1, P, d0, d1), line_cross(A2, P, d0, d1)
        for A, B in ((A1, B1), (A2, B2)):
            ax.plot(*np.array([A, B]).T, color="#6b6b69", lw=1.1, solid_capstyle="round", zorder=7)
            for pt in (A, B):
                ax.plot(*pt, marker="o", ms=2.6, mfc="white", mec="#6b6b69", mew=0.6, zorder=8)
        ax.plot([-21, A1[0]], [4.6, A1[1]], color="#6b6b69", lw=0.8, zorder=6)  # servo horn to the driver link
    ax.plot(*P, marker="o", ms=3.8, color=PURPLE, mec="white", mew=0.4, zorder=9)
    ax.set_xlim(-Lp - 2, 18); ax.set_ylim(-Lp - 8, 10); ax.set_aspect("equal"); ax.axis("off")


def common_pad_extension(view_of, mech, configs, x, qd=150.0, step=0.25, margin=0.3, max_ed=0.0):
    """One lengthening (ep proximal, ed distal, toward the joint) for every pad thickness in ``configs``: as long as
    every pair stays ``margin`` clear over 0..qd. Returns (ep, ed, gap at qd of the thickest pads)."""
    from shapely.geometry import Polygon as SPoly
    data = []
    for cf in configs:
        v = view_of(mech, cf, x)
        d0 = v.distal_pad(0.0)
        poses = []
        for qq in np.linspace(0.0, qd, 61):
            dq = v.distal_pad(qq)
            ang = np.arctan2(*(dq[1] - dq[0])[::-1]) - np.arctan2(*(d0[1] - d0[0])[::-1])
            poses.append((np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]]), dq[1]))
        data.append((v.proximal_pad().copy(), d0, poses))

    def padded(pp0, d0, ep, ed):
        pp = pp0.copy(); pp[[1, 2], 0] += ep
        dd = d0.copy(); dd[[0, 3], 0] -= ed
        return pp, dd

    def clear(ep, ed):
        for pp0, d0, poses in data:
            pp, dd = padded(pp0, d0, ep, ed)
            sp = SPoly(pp).buffer(margin)
            if any(sp.intersection(SPoly((dd - d0[1]) @ R.T + t)).area > 1e-4 for R, t in poses):
                return False
        return True
    ep = ed = 0.0
    for _ in range(3):
        while ep < 30 and clear(ep + step, ed):
            ep += step
        while ed + step <= max_ed and clear(ep, ed + step):
            ed += step
    pp0, d0, poses = data[0]
    pp, dd = padded(pp0, d0, ep, ed)
    R, t = poses[-1]
    return ep, ed, SPoly(pp).distance(SPoly((dd - d0[1]) @ R.T + t))


def faint_extended(ax, v, pads, pins, bodies=True):
    """The finger extended (q = 0), faint, under the flexed drawing."""
    from matplotlib.patches import Circle as _C
    n0p, n0l, n0c = len(ax.patches), len(ax.lines), len(ax.collections)
    v.draw(ax, 0.0, hit=set(), style="sketch")
    for p_ in ax.patches[n0p:]:
        p_.set_facecolor("#f3f3f2"); p_.set_edgecolor("#b5b5b3"); p_.set_alpha(0.5); p_.set_linewidth(0.4)
        p_.set_zorder(0.5)
    for ln in ax.lines[n0l:]:
        ln.set_color("#c4c4c2"); ln.set_linewidth(min(ln.get_linewidth(), 1.0)); ln.set_markersize(0)
        ln.set_zorder(0.6)
    for c in list(ax.collections[n0c:]):
        c.remove()
    if not pins:
        for p_ in list(ax.patches[n0p:]):
            if isinstance(p_, _C):
                p_.remove()
    if not bodies:
        for p_ in list(ax.patches[n0p:]):
            if not isinstance(p_, _C):
                p_.remove()
    for pad in pads:
        ax.add_patch(Polygon(pad, fc="#dbe6f6", ec="#9db6dd", lw=0.4, ls=(0, (2, 1)), zorder=0.8))


def fig2():
    """Single column, two panels stacked: (a) the poles each joint can reach, (b) the CoDe kinematic model over the
    CAD side view (paper/figures/cad/finger_side.png, registered on pivots A and B)."""
    WC = 3.45
    ha, hb = 1.24, 1.40  # (a) and (b) as wide as the column, (user, 2026-12-01)
    h = ha + hb + 0.10
    fig = plt.figure(figsize=(WC, h))
    head = h - 0.02

    def lab(x, y, text):
        fig.text(x / WC, y / h, text, fontsize=7.5, fontweight="bold", family="Nimbus Sans", va="top", ha="left")
    # (b) where each joint can put the pole (Study 0): the poles reachable over each design space
    from fig_mechanisms import cached_outlines, roller_pole
    lab(0.02, head, "(a) Achievable poles")
    pax = fig.add_axes((0.40 / WC, (hb + 0.10 + 0.30) / h, (WC - 0.46) / WC, (ha - 0.50) / h))
    # CFL: poles reachable at some q in [10, 120] deg, by two-position synthesis with closure checked
    # (fig2_pole_manifold.py, no sampling); RCJ: P(q) = r - i r tan(q/4) family over the same q and radii
    man = np.load(ROOT / "design" / "output" / "paper" / "fig2_pole_manifold.npz")
    reach = man["masks"].any(axis=0).astype(float)
    pax.axhspan(-12, -6, color="#e6e5e1", lw=0, zorder=0)
    pax.contourf(man["x"], man["z"], reach, levels=[0.5, 1.5], colors=["#dbe7f7"], zorder=0.5)
    pax.contour(man["x"], man["z"], reach, levels=[0.5], colors=[BLUE], linewidths=0.9, zorder=0.6)
    # RCJ, equal rollers, bound as the CFL's space: both pivots on the link line within the 90 mm finger, so
    # |AB| = 2r <= 90 mm, and r >= 9.5 mm for the pins' hardware; P(q) = r (1 - i tan(q/4)), q in [0, 120 deg]
    from scipy.spatial import ConvexHull
    rr = np.linspace(9.5, 45.0, 80)
    qq = np.radians(np.linspace(0.0, 120.0, 61))
    R_, Q_ = np.meshgrid(rr, qq)
    P_ = roller_pole(R_.ravel(), R_.ravel(), Q_.ravel())
    pts_ = np.c_[P_.real, P_.imag]
    pts_ = pts_[np.isfinite(pts_).all(1)]
    hull = pts_[ConvexHull(pts_).vertices]
    pax.fill(hull[:, 0], hull[:, 1], fc="#d3eeea", ec=TEAL, lw=0.9, zorder=3)  # the same style as CoDe's region
    pax.plot([-32, 60], [0, 0], color=GREY, lw=2.0, zorder=4)
    import matplotlib.patheffects as pe
    halo = [pe.withStroke(linewidth=2.2, foreground="white")]
    pax.text(-31, 1.2, "Revolute", fontsize=6.2, color=GREY, va="bottom", ha="left", path_effects=halo,
             zorder=6, fontweight="bold", family="Nimbus Sans")
    pax.text(-31, -13.2, "contact faces", fontsize=5.6, color=INK2, va="top", path_effects=halo, zorder=6)
    pax.text(-14, 18, "CFL (ours)", fontsize=6.4, color=BLUE, fontweight="bold", family="Nimbus Sans", va="top",
             path_effects=halo, zorder=6)
    pax.text(27, -3.0, "RCJ", fontsize=6.4, linespacing=1.0, ha="center", color=TEAL, fontweight="bold", family="Nimbus Sans", va="top",
             path_effects=halo, zorder=6)
    pax.set_xlim(-32, 55); pax.set_ylim(-27, 30)  # filling the column width (user, 2026-12-01), so not to scale
    pax.set_xlabel("along the finger (mm)", labelpad=1); pax.set_ylabel("above the\nlink line (mm)", labelpad=1, linespacing=1.0)
    clean(pax)
    # (c) the CFL's kinematic model (the CoDe prototype at 120 deg): pivots, fingertip, frame
    lab(0.02, hb + 0.06, "(b) CoDe kinematic model")
    from visualize.finger import view_of
    from visualize.finger.view import load_run
    from visualize.fronts import read_rows, with_role
    proto = ROOT / "report" / "study0" / "data" / "prototype_seeds.csv"
    row = with_role(read_rows(proto), "balanced")
    run = load_run(proto.parent / ("prototype_" + row["run"].split("/")[-1]))
    v = view_of(run.mechanism.name, run.config, list(run.mechanism.read_design(row)))
    qk = 0.0  # the extended pose only
    kax = fig.add_axes((0.02 / WC, 0.02 / h, (WC - 0.04) / WC, (hb - 0.10) / h))
    kax.set_xlim(4.0, 103); kax.set_ylim(-19.0, 20.0); kax.set_aspect("equal"); kax.axis("off")  # MCP servo cropped (user, 2026-12-01)
    # the CAD side view underneath, semi-transparent, registered on the pivots A and B (pixel centres read from
    # finger_side.png: A (1448, 480), B (1975, 492)); similarity transform, the image rotated about A
    from PIL import Image as _Im
    cad = _Im.open(ROOT / "paper" / "figures" / "cad" / "finger_side.png").convert("RGBA")
    uA, vA, uB, vB = 1448.0, 480.0, 1975.0, 492.0
    Bm = np.array([72.415, -0.065]); Am = np.array([44.1, 0.0])
    s_px = np.hypot(uB - uA, vB - vA) / np.linalg.norm(Bm - Am)
    tilt = 0.0  # the CAD as rendered, unrotated (user, 2026-11-28: the 1.2 deg A-B registration tilted the image);
    # every point drawn on it is read off its pixels below, so the diagram stays on the CAD
    cad = cad.rotate(tilt, center=(uA, vA), resample=_Im.BICUBIC, fillcolor=(255, 255, 255, 0))
    arr = np.asarray(cad).astype(float) / 255.0
    white = arr[..., :3].min(axis=2) > 0.97
    a = np.where(white, 0.0, 0.22)[..., None]  # more transparent, so the model and the pads read on top
    arr = a * arr[..., :3] + (1.0 - a)  # on white, so the PDF gets no soft mask
    Wp, Hp = cad.size
    kax.imshow(arr, extent=(Am[0] - uA / s_px, Am[0] + (Wp - uA) / s_px, Am[1] - (Hp - vA) / s_px, Am[1] + vA / s_px),
               zorder=1, interpolation="bilinear")
    # bodies only (servos, palm) from the sketch; the links are drawn here in grey shades
    n0p, n0l, n0c = len(kax.patches), len(kax.lines), len(kax.collections)
    v.draw(kax, qk, hit=set(), style="sketch")
    for p_ in list(kax.patches[n0p:]):  # the CAD shows the bodies; only the skeleton is drawn on top
        p_.remove()
    for ln in list(kax.lines[n0l:]):
        ln.remove()
    for c in list(kax.collections[n0c:]):
        c.remove()
    from matplotlib.patches import Circle as _C
    for p_ in list(kax.patches[n0p:]):
        if isinstance(p_, _C):
            p_.remove()
    four = v.joint
    st = four.sweep([qk])
    A, Ap = four.finger.joint.a.array, four.finger.joint.ap.array
    B, Bp, C = st.b[0], st.bp[0], st.tip[0]
    # the diagram follows the CAD (user, 2026-11-27): the points it shows are read off finger_side.png and mapped
    # through the same registration as the image (A, A' and B agree with the model within 1 mm; the built MCP axis,
    # pads and fingertip differ from the optimized design, so those come from the CAD); B' is the pin where the
    # link from A meets the distal lug, partly hidden under the driven link
    th = np.radians(tilt)

    def px(u, v_):
        du, dv = u - uA, v_ - vA
        return np.array([Am[0] + (du * np.cos(th) + dv * np.sin(th)) / s_px,
                         (du * np.sin(th) - dv * np.cos(th)) / s_px])
    Bp = px(1748.0, 372.0)
    A, Ap, B = px(1448.0, 480.0), px(1499.0, 260.0), px(1977.0, 491.0)
    O, C = px(852.0, 480.0), px(2388.0, 491.0)
    cad_pads = [[px(1060.0, 534.0), px(1580.0, 534.0), px(1580.0, 632.0), px(1060.0, 632.0)],
                [px(1772.0, 528.0), px(2388.0, 528.0), px(2388.0, 618.0), px(1772.0, 618.0)]]
    # (user, 2026-12-01) each pad sits just below the clearance of the pivot above it (A over the proximal pad, B over
    # the distal one), its top tangent to that clearance circle
    for k_, (nm_, pv) in enumerate((("a", A), ("b", B))):
        r_pv = run.config.packaging.pivot_radius_mm(nm_)
        top = max(q_[1] for q_ in cad_pads[k_])
        dz = top - (pv[1] - r_pv)
        cad_pads[k_] = [np.asarray(q_, float) - np.array([0.0, dz]) for q_ in cad_pads[k_]]
    d0 = v.distal_pad(0.0); dq = v.distal_pad(qk)
    ang = np.arctan2(*(dq[1] - dq[0])[::-1]) - np.arctan2(*(d0[1] - d0[0])[::-1])
    # proximal phalanx (ground link): O-A-A', dark grey
    kax.plot(*np.array([O, A]).T, color="#4a4a48", lw=2.0, solid_capstyle="round", zorder=10)
    kax.plot(*np.array([A, Ap]).T, color="#4a4a48", lw=2.0, solid_capstyle="round", zorder=10)
    kax.plot(*np.array([O, Ap]).T, color="#4a4a48", lw=2.0, solid_capstyle="round", zorder=10)
    kax.add_patch(Polygon([O, A, Ap], fc="#dcdcda", ec="none", alpha=0.55, zorder=9))  # the proximal phalanx, one rigid body
    # distal phalanx: B-B'-C, mid grey
    kax.plot(*np.array([B, C]).T, color="#9a9a98", lw=2.0, solid_capstyle="round", zorder=10)
    kax.plot(*np.array([B, Bp]).T, color="#9a9a98", lw=2.0, solid_capstyle="round", zorder=10)
    kax.plot(*np.array([Bp, C]).T, color="#9a9a98", lw=2.0, solid_capstyle="round", zorder=10)
    kax.add_patch(Polygon([B, Bp, C], fc="#ededeb", ec="none", alpha=0.55, zorder=9))  # the distal phalanx, one rigid body
    # the crossed links A'-B and A-B', black
    for p1, p2 in ((Ap, B), (A, Bp)):
        kax.plot(*np.array([p1, p2]).T, color=INK, lw=1.1, solid_capstyle="round", zorder=12)
    # the pads (mounted at the shallowest depth the structure allows), blue as in every figure
    for poly in cad_pads:
        kax.add_patch(Polygon(np.asarray(poly), fc="#9cc0ea", ec=BLUE, lw=0.6, alpha=0.85, zorder=8))
    # Delta t (user, 2026-11-28): a thicker pad deepens the contact surface; dashed: the proximal face of a pad
    # 4 mm thicker on the same mount, and the depth change between the two faces
    pl = [np.asarray(q_, float) for q_ in cad_pads[0]]
    nrm = (pl[3] - pl[0]) / np.linalg.norm(pl[3] - pl[0])
    DT = 4.0
    f0, f1 = pl[3], pl[2]
    kax.plot(*np.array([f0 + DT * nrm, f1 + DT * nrm]).T, color=BLUE, lw=0.8, ls=(0, (2.5, 1.5)), zorder=8)
    am = f0 + 0.18 * (f1 - f0)
    kax.annotate("", xy=am + DT * nrm, xytext=am, zorder=35,
                 arrowprops=dict(arrowstyle="<|-|>", lw=0.6, color=INK, mutation_scale=5, shrinkA=0, shrinkB=0))
    kax.text(*(am + 0.5 * DT * nrm + np.array([1.2, 0.0])), "$\\Delta t$", fontsize=7, va="center", ha="left",
             color=INK, zorder=36)
    # pivot packaging: the clearance each pin and its lugs need (filled), and the pivots: fixed filled, moving open
    pk = run.config.packaging
    for nm_, pt in (("a", A), ("ap", Ap), ("b", B), ("bp", Bp)):
        try:
            r_ = pk.pivot_radius_mm(nm_)
        except Exception:
            r_ = pk.pivot_clearance_diameter_mm / 2.0
        kax.add_patch(_C(pt, r_, fc="#cfcfcd", ec="#6b6b69", lw=0.5, alpha=0.6, zorder=13))
    for pt in (A, Ap):
        kax.plot(*pt, marker="o", ms=3.0, color=INK, zorder=30)
    for pt in (B, Bp):
        kax.plot(*pt, marker="o", ms=3.0, mfc="white", mec=INK, mew=0.7, zorder=30)
    for pt in (O, C):
        kax.plot(*pt, marker="o", ms=2.0, color=INK, zorder=30)
    pts = {"A": A, "A'": Ap, "B": B, "B'": Bp, "J": O}  # J: the MCP axis (O names the original hand); the fingertip
    # is labelled s(q) below, bold like c(q): the two tracked points (user, 2026-12-01)
    offs = {"A": (-11, 7), "A'": (-16, 9), "B": (-13, 1), "B'": (9, 11), "S": (6, -5), "J": (-6, -8)}  # clear of the
    # pivot clearance circles (user, 2026-12-01)
    for nm_, at in pts.items():
        kax.annotate(f"${nm_}$", xy=at, xytext=offs[nm_], textcoords="offset points", fontsize=7, ha="center",
                     va="center", color=INK, zorder=31)
    kax.annotate("$\\mathbf{s}(q)$", xy=tuple(C), xytext=(9, -6), textcoords="offset points", fontsize=7, ha="center",
                 va="center", color=INK, zorder=31)
    import matplotlib.patheffects as pe
    halo = [pe.withStroke(linewidth=2.6, foreground="white")]
    arrow = dict(arrowstyle="-|>", lw=0.8, color=INK, mutation_scale=7, shrinkA=0, shrinkB=0, path_effects=halo)
    ox, oz = O
    kax.annotate("", xy=(ox, oz + 15), xytext=(ox, oz), arrowprops=arrow, zorder=35)
    kax.annotate("", xy=(ox + 15, oz - 0.01), xytext=(ox, oz), arrowprops=dict(arrow, color="#2b2b2b"), zorder=35)
    kax.text(ox + 16.0, oz + 1.0, "$x$", fontsize=6.5, va="bottom", zorder=36, path_effects=halo)
    kax.text(ox - 1.5, oz + 15.5, "$z$", fontsize=6.5, ha="right", zorder=36, path_effects=halo)
    kax.text(ox + 1.5, oz + 9, "$\\mathcal{F}_\\mathrm{base}$", fontsize=8, ha="left", math_fontfamily="stix", zorder=36,
             path_effects=halo)
    # F_prox (user, 2026-12-01): the frame on the proximal contact surface (the pad's face), axes as F_base's, in
    # which the distal contact point c(q), the distal face below the fingertip, is tracked (Eq. 8); labelled c(q), drawn at q = 0 (user, 2026-12-01)
    fp = np.asarray(cad_pads[0][3], float) + 0.55 * (np.asarray(cad_pads[0][2], float) - np.asarray(cad_pads[0][3], float))
    kax.annotate("", xy=(fp[0], fp[1] + 9), xytext=tuple(fp), arrowprops=arrow, zorder=35)
    kax.annotate("", xy=(fp[0] + 9, fp[1]), xytext=tuple(fp), arrowprops=arrow, zorder=35)
    kax.plot(*fp, marker="o", ms=2.0, color=INK, zorder=36)
    kax.text(fp[0] + 1.2, fp[1] + 0.7, "$\\mathcal{F}_\\mathrm{prox}$", fontsize=8, ha="left", va="bottom",
             math_fontfamily="stix", zorder=36, path_effects=halo)
    # t and G (user, 2026-12-01): the contact surfaces' depth below the link line, beside the proximal pad, and the
    # gap G between the pads' joint-side corners (Eq. 1: G >= max 2[t - z]_+ tan(q/2)), in the Delta t mark's style
    dim = dict(arrowstyle="<|-|>", lw=0.6, color=INK, mutation_scale=5, shrinkA=0, shrinkB=0)
    p0 = [np.asarray(q_, float) for q_ in cad_pads[0]]
    d0_ = [np.asarray(q_, float) for q_ in cad_pads[1]]
    xt = p0[0][0] - 2.0
    kax.annotate("", xy=(xt, p0[3][1]), xytext=(xt, 0.0), arrowprops=dim, zorder=35)
    kax.text(xt - 0.8, 0.5 * p0[3][1], "$t$", fontsize=7, ha="right", va="center", color=INK, zorder=36,
             path_effects=halo)
    zg = 0.5 * (p0[1][1] + p0[2][1])
    kax.annotate("", xy=(d0_[0][0], zg), xytext=(p0[1][0], zg), arrowprops=dim, zorder=35)
    kax.text(0.5 * (p0[1][0] + d0_[0][0]), zg + 0.8, "$G$", fontsize=7, ha="center", va="bottom",
             color=INK, zorder=36, path_effects=halo)
    cpt = np.asarray(cad_pads[1][2], float)
    kax.plot(*cpt, marker="o", ms=3.0, color=INK, zorder=36)
    kax.annotate("$\\mathbf{c}(q)$", xy=tuple(cpt), xytext=(-13, -5), textcoords="offset points", fontsize=7, ha="center",
                 va="center", color=INK, zorder=36, path_effects=halo)
    # the two tracked points' paths over the first degrees of flexion (user, 2026-12-01): dotted, no mechanism overlay;
    # the distal phalanx's rigid motion from its pivots B, B' in the model, applied to the drawn points
    QT = 12.0
    qs_ = np.linspace(0.0, QT, 25)
    swq = four.sweep(qs_)
    b0, bp0 = swq.b[0], swq.bp[0]
    ang0 = np.arctan2(*(bp0 - b0)[::-1])
    for pt0 in (np.asarray(C, float), cpt):
        path_ = []
        for k_ in range(len(qs_)):
            th_ = np.arctan2(*(swq.bp[k_] - swq.b[k_])[::-1]) - ang0
            Rq = np.array([[np.cos(th_), -np.sin(th_)], [np.sin(th_), np.cos(th_)]])
            path_.append(swq.b[k_] + Rq @ (pt0 - b0))
        path_ = np.array(path_)
        kax.plot(*path_[:-2].T, color=INK2, lw=1.0, ls=(0, (0.1, 1.8)), dash_capstyle="round", zorder=34)
        kax.annotate("", xy=tuple(path_[-1]), xytext=tuple(path_[-3]), zorder=34,
                     arrowprops=dict(arrowstyle="-|>", lw=0.6, color=INK2, mutation_scale=5, shrinkA=0, shrinkB=0))
    # the pole p(q) (user, 2026-12-02): the finite-displacement pole of the distal phalanx relative to the proximal one,
    # from the model's B, B' (p = B(q) + R_q (p - B(0))); at q -> 0 it is the crossing of the links. Over 12 deg it
    # moves < 1 mm, so its path is drawn over the whole range [0, 120 deg], dotted like c(q) and s(q)
    qp = np.linspace(0.5, 120.0, 120)
    swp = four.sweep(qp)
    pole_ = []
    for k_ in range(len(qp)):
        th_ = np.arctan2(*(swp.bp[k_] - swp.b[k_])[::-1]) - ang0
        Rq = np.array([[np.cos(th_), -np.sin(th_)], [np.sin(th_), np.cos(th_)]])
        pole_.append(np.linalg.solve(np.eye(2) - Rq, swp.b[k_] - Rq @ b0))
    pole_ = np.array(pole_)
    kax.plot(*pole_[:-4].T, color=INK2, lw=1.0, ls=(0, (0.1, 1.8)), dash_capstyle="round", zorder=34,
             path_effects=[pe.withStroke(linewidth=2.0, foreground="white")])
    kax.annotate("", xy=tuple(pole_[-1]), xytext=tuple(pole_[-5]), zorder=34,
                 arrowprops=dict(arrowstyle="-|>", lw=0.6, color=INK2, mutation_scale=5, shrinkA=0, shrinkB=0))
    kax.plot(*pole_[0], marker="D", ms=2.8, mfc=INK, mec="white", mew=0.5, zorder=37)
    kax.annotate("$\\mathbf{p}(q)$", xy=tuple(pole_[0]), xytext=(-10, 4), textcoords="offset points", fontsize=7,
                 ha="center", va="center", color=INK, zorder=37, path_effects=halo)
    # legend for what is drawn on the CAD: pads and pivot clearance
    LX, LY = 57.0, 16.5  # the legend in the empty top right, above the distal phalanx (user, 2026-12-01)
    kax.add_patch(Polygon([(LX, LY - 1), (LX + 6, LY - 1), (LX + 6, LY + 1), (LX, LY + 1)], fc="#9cc0ea", ec=BLUE, lw=0.6,
                          zorder=8))
    kax.text(LX + 7, LY, "pad", fontsize=5.8, va="center", color=INK2, zorder=36)
    kax.add_patch(_C((LX + 16.5, LY), 1.6, fc="#cfcfcd", ec="#6b6b69", lw=0.5, alpha=0.6, zorder=13))
    kax.text(LX + 19, LY, "pivot clearance", fontsize=5.8, va="center", color=INK2, zorder=36)
    save_figure(fig, DEST / "fig2.pdf")
    plt.close(fig)
    print("fig2", h)


# ------------------------------------------------------------------------------------------------------------ Fig. 3
def common_interval(pf, df):
    """The distances T = T_1 & T_2 from the faces' crossing X (problem formulation A.3, occlusion ignored), and X and
    the two open rays; None if parallel or empty."""
    rays = []
    for f in (pf, df):
        a = f[0] - f[1]
        rays.append(a / np.linalg.norm(a))
    cross = rays[0][0] * rays[1][1] - rays[0][1] * rays[1][0]
    if abs(cross) < 1e-9:
        return None
    gap = df[1] - pf[1]
    s = (gap[0] * rays[1][1] - gap[1] * rays[1][0]) / cross
    X = pf[1] + s * rays[0]
    spans = []
    for f, r in zip((pf, df), rays):
        a, b = float((f[0] - X) @ r), float((f[1] - X) @ r)
        spans.append((max(min(a, b), 0.0), max(a, b)))
    lo, hi = max(spans[0][0], spans[1][0]), min(spans[0][1], spans[1][1])
    return (X, rays, lo, hi) if hi > lo else None


def draw_geometry(ax, view, colour, q, faint=True, pins=True):
    """The design at 0 (faint) and q deg (solid): mechanism grey, mounted pads light, the part of each contact face
    that holds the inscribed cylinder at q (paired coverage) dark."""
    import matplotlib.colors as mc
    light = mc.to_hex(np.array(mc.to_rgb(colour)) * 0.35 + 0.65)
    for qq, alpha in (((0.0, 0.22), (q, 1.0)) if faint else ((q, 1.0),)):
        n0p, n0l, n0c = len(ax.patches), len(ax.lines), len(ax.collections)
        view.draw(ax, qq, hit=set(), style="sketch")
        for p in ax.patches[n0p:]:
            p.set_facecolor("#e3e3e1" if alpha == 1 else "#f1f1f0"); p.set_edgecolor("#8c8c8c"); p.set_alpha(alpha)
            p.set_linewidth(0.5)
        for ln in ax.lines[n0l:]:
            ln.set_color("#8c8c8c"); ln.set_alpha(alpha); ln.set_linewidth(min(ln.get_linewidth(), 1.2))
            ln.set_markersize(min(ln.get_markersize(), 2.5))
            ln.set_markerfacecolor("#a8a8a6"); ln.set_markeredgecolor("#8c8c8c")
        for c in ax.collections[n0c:]:
            c.set_facecolor("#a8a8a6"); c.set_edgecolor("#8c8c8c"); c.set_alpha(alpha)
        if not pins:  # no pivot dots or joint discs
            from matplotlib.patches import Circle as _C
            for c in list(ax.collections[n0c:]):
                c.remove()
            for p_ in list(ax.patches[n0p:]):
                if isinstance(p_, _C):
                    p_.remove()
        for pad in (view.proximal_pad(), view.distal_pad(qq)):
            ax.add_patch(Polygon(pad, fc=light, ec=colour, lw=0.4, alpha=alpha, zorder=20))
    pf = view.proximal_pad()[[0, 1]]
    dpad = view.distal_pad(q)
    df = dpad[[1, 0]]
    got = common_interval(pf, df)
    if got:
        X, rays, lo, hi = got
        for r in rays:
            seg = np.array([X + lo * r, X + hi * r])
            ax.plot(*seg.T, color=colour, lw=2.4, solid_capstyle="butt", zorder=25)


def fig3():
    import one_finger
    from core.optimization.mechanism import read_config_file
    from visualize import sketch
    from visualize.finger import view_of
    sketch.SHOW_GROUND = False
    cfg = read_config_file(one_finger.DEFAULT_CONFIG)
    q_req, h_rep = 120.0, 7.0
    views = {}
    for key in ARCH:
        ds = one_finger.study1_designs(key, cfg["architectures"][key], q_req, cfg)
        views[key] = view_of(ds[h_rep].mechanism, ds[h_rep].config, ds[h_rep].x)
    probe_fig, probe = plt.subplots()
    for v in views.values():
        v.draw(probe, 0.0, hit=set(), style="sketch"); v.draw(probe, q_req, hit=set(), style="sketch")
    box = probe.dataLim
    plt.close(probe_fig)
    xlim, ylim = (box.x0 - 2, box.x1 + 2), (box.y0 - 2, box.y1 + 2)
    aspect = (ylim[1] - ylim[0]) / (xlim[1] - xlim[0])
    s1 = rows(OUT / "study1_thickness_coverage" / "summary.csv")
    s2 = rows(ROOT / "report" / "study2" / "data" / "study2_redesign_eq9_summary.csv")  # Eq. 9 form (pivot heights above the link line), 2026-11-28
    traj = json.loads((ROOT / "design" / "output" / "paper" / "fig3_paths_q120_3to7.json").read_text())
    # layout (user, 2026-12-01): (a) the optimized designs 2 x 2, (b) the coverage evaluation 3 x 1 beside it, and on
    # the right (c) the coverage of every condition above (d) the redesigns, each 1 x 3 with the same q_req columns
    h = 1.88
    cell = (h - 0.17) / 2  # name, drawing, coverage value
    gh = cell - 0.27  # room between a cell's coverage value and the next cell's name
    gw = gh / aspect
    row1 = h
    fig = plt.figure(figsize=(W, h))
    # (a): optimized geometry, one scale, 2 x 2
    label(fig, 0.02, h - 0.02, f"(a) Optimized, {h_rep:.0f} mm, $q_{{\\mathrm{{req}}}}={q_req:.0f}^\\circ$", h)
    for i, key in enumerate(ARCH):
        cx0, ctop = 0.04 + (i % 2) * (gw + 0.06), h - 0.17 - (i // 2) * cell
        ax = fig.add_axes((cx0 / W, (ctop - 0.10 - gh) / h, gw / W, gh / h))
        ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_aspect("equal"); ax.axis("off")
        draw_geometry(ax, views[key], ARCH[key][1], q_req)
        c = next(float(r["c_pad_mean"]) for r in s1 if r["architecture"] == S1NAME[key]
                 and float(r["required_flexion_deg"]) == q_req and float(r["thickness_mm"]) == h_rep)
        fig.text((cx0 + gw / 2) / W, ctop / h, ARCH[key][0], fontsize=6.6,
                 color=ARCH[key][1], ha="center", va="top", fontweight="bold" if key == "cfl" else "normal", family="Nimbus Sans" if key == "cfl" else "Helvetica Light")
        fig.text((cx0 + gw / 2) / W, (ctop - 0.11 - gh) / h, f"$\\bar C$ = {100 * c:.0f}%",
                 fontsize=6.2, color=ARCH[key][1], ha="center", va="top")
    # (c): coverage dots, every condition, top right
    BX = 0.04 + 2 * gw + 0.06 + 0.10  # (b) beside (a)
    # (b)'s panels share one scale, each as tall as what it draws, filling the column from its title down to the
    # figure's bottom like (a) and (d) (user, 2026-12-01)
    vq = views["cfl"]
    QB, BXL, BTOP = (90.0, 105.0, 120.0), (-42.0, 64.0), 18.0
    bymin = []
    for qe in QB:
        lows = [min(vq.proximal_pad()[:, 1].min(), vq.distal_pad(qe)[:, 1].min())]
        got = common_interval(vq.proximal_pad()[[0, 1]], vq.distal_pad(qe)[[1, 0]])
        if got:
            X, rays, lo, hi = got
            alpha = 0.5 * np.arccos(np.clip(rays[0] @ rays[1], -1, 1))
            bis = (rays[0] + rays[1]) / np.linalg.norm(rays[0] + rays[1])
            for tt in np.linspace(max(lo, 0.35 * hi), hi, 4):
                lows.append((X + bis * tt / np.cos(alpha))[1] - tt * np.tan(alpha))
        bymin.append(min(lows) - 1.5)
    BT = 0.11  # a panel's title row
    bscale = (h - 0.17 - 0.04 - 3 * BT) / sum(BTOP - y for y in bymin)  # in per mm
    bw = bscale * (BXL[1] - BXL[0])
    RX = BX + bw + 0.10  # the right block
    PX0 = RX + 0.34
    LGW = 0.74  # the legend, a column at the right edge (user, 2026-12-01)
    PW = (W - 0.04 - LGW - PX0 - 2 * 0.08) / 3
    PMID = PX0 + 1.5 * PW + 0.08  # the plots' centre: (c) and (d) titles centred over them
    label(fig, PMID, h - 0.02, "(c) Coverage", h, ha="center")
    for j, q in enumerate((90.0, 120.0, 150.0)):
        ax = fig.add_axes(((PX0 + j * (PW + 0.08)) / W, (h - 0.70) / h, PW / W, 0.42 / h))
        for k, key in enumerate(ARCH):
            for hh in (3.0, 5.0, 7.0, 9.0):
                r = [x for x in s1 if x["architecture"] == S1NAME[key] and float(x["required_flexion_deg"]) == q
                     and float(x["thickness_mm"]) == hh]
                x = hh + (k - 1.5) * 0.32
                if r and float(r[0]["c_pad_mean"]) > 0.3:
                    ax.plot(x, 100 * float(r[0]["c_pad_mean"]), ls="none", marker=ARCH[key][2], ms=3.0,
                            color=ARCH[key][1], mec="white", mew=0.3, zorder=3)
                else:
                    ax.plot(x, 46, ls="none", marker="x", ms=2.8, color=ARCH[key][1], mew=0.7, clip_on=False)
        ax.set_xticks([3, 5, 7, 9]); ax.set_xlim(2, 10); ax.set_ylim(45, 88)
        ax.set_title(f"$q_{{\\mathrm{{req}}}}={q:.0f}^\\circ$", fontsize=6.4, pad=1)
        if j == 0:
            ax.set_ylabel("$\\bar C$ (%)", labelpad=1)
        else:
            ax.set_yticklabels([])
        # no x label: (c) and (d) share the thickness axis, labelled once under (d) (user, 2026-12-01)
        clean(ax)
    # (b) left: how coverage is measured (problem formulation A.3): at each pose of Q_eval the pads' faces, extended,
    # cross at X; a cylinder inscribed in the V touches both faces at the same distance t from X; the pads hold it
    # together over T = T1 & T2 (dark), shown with the smallest and the largest such cylinder
    label(fig, BX, h - 0.02, "(b) Scoring", h)
    ytop = h - 0.17
    for i, qe in enumerate(QB):
        bh = bscale * (BTOP - bymin[i])
        ytop -= BT
        ax = fig.add_axes((BX / W, (ytop - bh) / h, bw / W, bh / h))
        ytop -= bh
        ax.set_aspect("equal"); ax.axis("off")
        n0p, n0l, n0c = len(ax.patches), len(ax.lines), len(ax.collections)
        vq.draw(ax, qe, hit=set(), style="sketch")
        for p_ in ax.patches[n0p:]:
            p_.set_facecolor("#ececea"); p_.set_edgecolor("#a8a8a6"); p_.set_linewidth(0.4)
        for ln in ax.lines[n0l:]:
            ln.set_color("#b0b0ae"); ln.set_linewidth(min(ln.get_linewidth(), 1.0)); ln.set_markersize(0)
        for c in list(ax.collections[n0c:]):
            c.remove()
        for pad in (vq.proximal_pad(), vq.distal_pad(qe)):
            ax.add_patch(Polygon(pad, fc="#d6e4f5", ec=BLUE, lw=0.5, zorder=20))
        pf = vq.proximal_pad()[[0, 1]]
        df = vq.distal_pad(qe)[[1, 0]]
        got = common_interval(pf, df)
        GREEN = "#1f9a4a"
        if got:
            X, rays, lo, hi = got
            alpha = 0.5 * np.arccos(np.clip(rays[0] @ rays[1], -1, 1))
            bis = (rays[0] + rays[1]) / np.linalg.norm(rays[0] + rays[1])
            for r_ in rays:  # each face's line, dashed, across the panel
                ax.plot(*np.array([X - 40 * r_, X + 40 * r_]).T, color=GREEN, lw=0.5, ls=(0, (3, 2)), zorder=21, clip_on=True)
                ax.plot(*np.array([X + lo * r_, X + hi * r_]).T, color=GREEN, lw=2.2, solid_capstyle="butt",
                        zorder=25)
            for tt in np.linspace(max(lo, 0.35 * hi), hi, 4):  # inscribed cylinders over T
                ctr = X + bis * tt / np.cos(alpha)
                ax.add_patch(Circle(ctr, tt * np.tan(alpha), fc="none", ec=GREEN, lw=0.6, zorder=22))
        ax.set_xlim(*BXL); ax.set_ylim(bymin[i], BTOP)
        ax.set_title(f"$q={qe:.0f}^\\circ$", fontsize=6.4, pad=1)
    label(fig, PMID, h - 0.92, "(d) Redesign, $3\\to5,7,9$ mm", h, ha="center")
    # (c) right: each redesign's Delta_d^p in mm against the fixed-axis bound 2 sin(q/2)|Delta t| (dashed), every
    # condition (user, 2026-11-28: mm, not a normalized share); x: no feasible redesign
    YHI = 0.0
    for q in (90.0, 120.0, 150.0):
        for key in ARCH:
            for hh in (5.0, 7.0, 9.0):
                r = [x for x in s2 if x["architecture"] == key and float(x["required_flexion_deg"]) == q
                     and float(x["to_mm"]) == hh]
                if r and r[0]["change_at_most_c_pad"] not in ("", "nan"):
                    YHI = max(YHI, LF * float(r[0]["change_at_most_c_pad"]))
    YHI = 2 * np.ceil(YHI / 2 + 0.5)
    print("fig3c top", YHI)
    for j, q in enumerate((90.0, 120.0, 150.0)):
        ax = fig.add_axes(((PX0 + j * (PW + 0.08)) / W, 0.30 / h, PW / W, (h - 1.08 - 0.30) / h))
        hs_ = np.array([4.4, 5.0, 7.0, 9.0, 9.6])
        ax.plot(hs_, 2 * np.sin(np.radians(q) / 2) * (hs_ - 3.0), color=INK, lw=0.8, ls=(0, (1.5, 1.2)), zorder=1)
        for k, key in enumerate(ARCH):
            for hh in (5.0, 7.0, 9.0):
                r = [x for x in s2 if x["architecture"] == key and float(x["required_flexion_deg"]) == q
                     and float(x["to_mm"]) == hh]
                x = hh + (k - 1.5) * 0.32
                if r and r[0]["change_at_most_c_pad"] not in ("", "nan"):
                    ax.plot(x, LF * float(r[0]["change_at_most_c_pad"]), ls="none", marker=ARCH[key][2], ms=3.0,
                            color=ARCH[key][1], mec="white", mew=0.3, zorder=3, clip_on=False)
                else:
                    ax.plot(x, YHI - 0.6, ls="none", marker="x", ms=2.8, color=ARCH[key][1], mew=0.7, clip_on=False)
        ax.set_xticks([5, 7, 9]); ax.set_xlim(4, 10); ax.set_ylim(0, YHI)
        # no column titles: (d) shares (c)'s q_req columns (user, 2026-12-01)
        if j == 0:
            ax.set_ylabel("$\\Delta_\\mathrm{prox}$ (mm)", labelpad=1)
        else:
            ax.set_yticklabels([])
        if j == 1:
            ax.set_xlabel("interface thickness (mm)", labelpad=1, fontsize=6.2)
        if j == 2:
            ax.text(9.9, 2 * np.sin(np.radians(q) / 2) * 6.6 + 0.6, "fixed axis", fontsize=5.6, color=INK2,
                    va="bottom", ha="right")
        clean(ax)
    handles = [plt.Line2D([], [], ls="none", marker=ARCH[k][2], ms=3.4, color=ARCH[k][1], label=ARCH[k][0])
               for k in ARCH]
    handles.append(plt.Line2D([], [], ls="none", marker="x", ms=3.0, mew=0.7, color=INK2, label="infeasible"))
    fig.legend(handles=handles, loc="center left", bbox_to_anchor=((W - 0.02 - LGW) / W, 0.5), ncol=1, frameon=False,
               fontsize=6.0, handletextpad=0.2, labelspacing=0.8)
    save_figure(fig, DEST / "fig3.pdf")
    plt.close(fig)
    print("fig3", h)


# ------------------------------------------------------------------------------------------------------------ Fig. 4
def task_icon(ax, kind):
    """A two-pad finger and its object, drawn for the task (schematic)."""
    ax.set_xlim(-11, 5); ax.set_ylim(-9, 6); ax.set_aspect("equal"); ax.axis("off")
    ax.plot([-9, 1], [4, 4], color=INK2, lw=1.4, solid_capstyle="round")
    ax.add_patch(Rectangle((-8.5, 2.6), 9, 1.4, fc="#c9d9f2", ec=BLUE, lw=0.5))
    d = rot([[1, 4], [1, -6]], 0, np.array([1, 4]))
    ax.plot(*d.T, color=INK2, lw=1.4, solid_capstyle="round")
    ax.add_patch(Rectangle((-0.4, -5.5), 1.4, 9, fc="#c9d9f2", ec=BLUE, lw=0.5))
    arrow = dict(arrowstyle="-|>", lw=0.9, color=INK, mutation_scale=6)
    if kind in ("friction", "stiffness"):
        ax.add_patch(Circle((-3.6, -1.7), 4.2, fc="#f2e2cc", ec="#9a7a52", lw=0.6))
        ax.add_patch(FancyArrowPatch((-3.6, -1.7), (-8.8, -7.5), **arrow))
        return ("pull-out load; pad friction $1.3\\to2.0$" if kind == "friction" else
                "pull-out load; pad stiffness $2.5\\to1.0$ kN/m")
    elif kind == "acquire":
        ax.add_patch(Circle((-5.0, -4.0), 3.4, fc="#f2e2cc", ec="#9a7a52", lw=0.6))
        ax.add_patch(FancyArrowPatch((-7.5, -6.8), (-4.0, -3.0), **arrow))
        return "close and draw the object in; pad friction"
    else:
        ax.add_patch(Circle((-3.6, -1.7), 4.2, fc="#f2e2cc", ec="#9a7a52", lw=0.6))
        ax.plot([-3.6, -3.6], [-1.7, 2.0], color="#9a7a52", lw=0.8)
        ax.add_patch(FancyArrowPatch((-8.6, -1.0), (-6.0, -5.6), connectionstyle="arc3,rad=0.4", **arrow))
        return "turn a sprung dial $45^\\circ$; pad friction"


FIG4_BIAS = os.environ.get("FIG4_BIAS", "1") == "1"  # the paper uses the effect-error curves (user, 2026-11-28)
"""Fig. 4 plots each redesign's friction-effect error (its effect minus O's) instead of its two trajectories."""


def fig4():
    """Study 3: four Drake tasks under O's reused command (the hook pull, 38, is in the text: paper/SSoT.md 6.1). Per task: three frames; R and U's object response minus O's
    over E's pairs (median, quartiles; friction 1.3 circles, 2.0 diamonds); each redesign's friction effect minus O's;
    and under the bottom panel each task's error E (median |bias| over placements) for CoDe, Skeleton and Coverage with point
    and hydroelastic contact. Data: report/study3/data/fig4_sync.json (fig4_sync.py)."""
    from PIL import Image
    from scipy.stats import rankdata, spearmanr
    d = json.load(open(S3 / "fig4_sync.json"))
    DV = d["deviation"]
    # (title, task key, image, x label, response label, effect label)
    cols = (("Power-grasp hold", "pull", "power_grasp_hold_iso.png", "cylinder displacement (mm)",
             "load deviation (N)", "effect bias (N)"),
            ("Grasp acquisition", "acquire", "grasp_acquisition.png", "time (s)", "drawn-in deviation (mm)",
             "effect bias (mm)"),
            ("Pad-turned dial", "dial", "fingertip_disk.png", "time (s)", "rotation deviation (deg)",
             "effect bias (deg)"),
            ("Box pivot", "pivot", "fingertip_pivot.png", "time (s)", "tilt deviation (deg)",
             "effect bias (deg)"))
    HC = {"O": INK, "C": BLUE, "U": AMBER, "S": TEAL}
    RED = tuple(hh for hh in ("C", "U", "S") if f"{hh}_1.3" in next(iter(DV.values())))
    RB = 0.0  # the learned policies are Fig. 5 (fig5), after the v35 review found Fig. 4 overloaded
    B = 0.24 + RB  # room for the two motion-change rows under each task's E rows, and the band below
    LG = 0.20  # the legend's row between the renders and the trajectories
    D = 0.12  # the bottom legend's room, now unused
    NB = 0.85  # the bias row dropped to fit 5 pages (2026-11-27): E under each task carries it
    NT = 0.62  # the E / Delta / rho rows moved to Table II (user, 2026-11-28)
    PH = 0.40  # a scatter panel's height
    ROW2 = PH + 0.13  # the hydroelastic row under the point-contact one (user, 2026-12-01)
    h = 3.24 + B + LG - D - NB - NT + ROW2 - (0.64 - PH) - 0.27  # one-line x labels: symbols only (user, 2026-12-01)
    fig = plt.figure(figsize=(W, h))
    left, gapc = 0.22, 0.06  # room for the two-line y label (user, 2026-12-01)
    cw = (W - left - 0.04 - gapc * (len(cols) - 1)) / len(cols)
    tab = {}  # the task table (user, 2026-11-28: Fig. 4's numbers as a table, sections/table_tasks.tex)
    for i, (name, key, img, xl, yl, el) in enumerate(cols):
        x0 = left + i * (cw + gapc)
        tab[key] = {"name": name}
        fig.text((x0 + cw / 2) / W, (h - 0.02) / h, name, fontsize=7, fontweight="bold", ha="center", va="top")
        ia = fig.add_axes((x0 / W, (h - 0.47) / h, cw / W, 0.30 / h))
        strip = np.asarray(Image.open(ROOT / "report" / "study3" / "figures" / img).convert("RGB"))
        wq = strip.shape[1] // 3
        rr = np.nonzero((strip.min(axis=2) < 240).any(axis=1))[0]
        frames = []
        for fr in range(3):  # the three time steps, each cropped to its ink, at one height
            sub = strip[rr.min():rr.max() + 1, fr * wq:(fr + 1) * wq]
            cc = np.nonzero((sub.min(axis=2) < 240).any(axis=0))[0]
            frames.append(sub[:, max(cc.min() - 6, 0):cc.max() + 7])
        gap = np.full((frames[0].shape[0], 12, 3), 255, np.uint8)
        ia.imshow(np.concatenate([frames[0], gap, frames[1], gap, frames[2]], axis=1))
        ia.axis("off"); ia.set_aspect("equal", anchor="C")
        dv = DV[key]
        x = np.asarray(dv["x"])
        # the friction effect each hand measures (same hand, 2.0 minus 1.3); O's is the effect of friction alone, the
        # gap to it (shaded) is what the changed finger adds; end labels: share of O's effect
        # the trajectories as deviation from O: R and U minus O on each placement, at each friction (0: O's own)
        # (user, 2026-12-01) the principle, not three curves: every 7 mm redesign's error E (point contact) against
        # its contact-surface change and against its skeleton change, side by side on one E axis; the correlation
        # set in grey, the three named redesigns in colour. No fit lines (paper SSoT 6.1); rho is in Table II.
        hands_ = d["tasks"][key]["hands"]
        src_ = hands_
        if key in ("dial", "pivot"):  # the randomized tasks: point contact on the 32 draws the hydro rerun used
            f32 = {"dial": "drake_e29z_point_first32.json", "pivot": "drake_e35_point_first32.json"}[key]
            src_ = {r["hand"]: r for r in json.load(open(S3 / f32))["rows"]}
            src_ = {**src_, **d.get("first32", {}).get(key, {})}  # the named hands on the same 32 draws (Table II's E)
        pw = (cw - 0.36 - 0.07) / 2
        # readable at first sight (user, 2026-12-01): the x axes named in words, each panel's Spearman rho above it
        # (over the correlation set: CoDe and Skeleton scored outside it), the y axis in words; no E <= 15% band and
        # no AUC (the bound was arbitrary). Two rows: point contact, then hydroelastic contact (user, 2026-12-01)
        for row_, (rname, rsrc) in enumerate((("point", src_), ("hydroelastic", d["hydro"][key]))):
            pts_ = [(hh, hands_[hh]["d_contact"], hands_[hh]["d_skel"], 100 * rsrc[hh]["E"]) for hh in hands_
                    if rsrc.get(hh) and rsrc[hh].get("E") is not None]
            ytop = 1.12 * max(p_[3] for p_ in pts_)
            corr_ = [p_ for p_ in pts_ if p_[0] not in ("C", "S")]
            mkr, msc = ("o", 1.0) if row_ == 0 else ("D", 0.82)  # hydroelastic as diamonds (user, 2026-12-01)
            for m_, (col_i, xlab, xmax, xt) in enumerate(((1, "$\\Delta_\\mathrm{prox}$ (mm)", 7.4, (0, 3, 6)),
                                                          (2, "$\\Delta_\\mathrm{skel}$ (mm)", 13.8, (0, 6, 12)))):
                ra = fig.add_axes(((x0 + 0.30 + m_ * (pw + 0.07)) / W, (h - 0.74 - PH - row_ * ROW2) / h, pw / W, PH / h))
                for p_ in pts_:
                    if p_[0] not in HC:
                        ra.plot(p_[col_i], p_[3], ls="none", marker=mkr, ms=2.6 * msc, mfc="#a9a9a7", mec="white", mew=0.3, zorder=2)
                for hh in ("U", "S", "C"):
                    p_ = next((q_ for q_ in pts_ if q_[0] == hh), None)
                    if p_:
                        ra.plot(p_[col_i], p_[3], ls="none", marker=mkr, ms=4.2 * msc, mfc=HC[hh], mec="white", mew=0.5, zorder=4)
                r_ = spearmanr([p_[3] for p_ in corr_], [p_[col_i] for p_ in corr_])
                rtxt = f"{r_.correlation:+.2f}".replace("+0.", ".").replace("-0.", "\u2212.") + ("*" if r_.pvalue < 0.05 else "")
                # n: hands in the correlation set scored in this task and contact model (user, 2026-12-04: n in the
                # plot, not the caption; the hold has 16, as its two largest-Delta_prox redesigns cannot hold)
                ra.set_title(f"$\\rho$ = {rtxt}, $n$ = {len(corr_)}", fontsize=5.8, pad=1.5,
                             color=INK if r_.pvalue < 0.05 else INK2)
                ra.set_xlim(-0.04 * xmax, xmax); ra.set_ylim(0, ytop); ra.set_xticks(xt)
                if row_ == 1:
                    ra.set_xlabel(xlab, labelpad=1, fontsize=5.8, linespacing=1.0)
                else:
                    ra.set_xticklabels([])
                if m_ == 0:
                    if i == 0:
                        ra.set_ylabel(rname, labelpad=1, fontsize=5.8)
                else:
                    ra.set_yticklabels([])
                clean(ra)
        # the task's error E (median |bias| over placements) in both contact models; "n/a": no valid pair
        pt = d["tasks"][key]["hands"]
        if key in ("dial", "pivot"):  # the randomized tasks: point on the 32 draws the hydro rerun used
            f32 = {"dial": "drake_e29z_point_first32.json", "pivot": "drake_e35_point_first32.json"}[key]
            pt = d["first32"][key] if "first32" in d else {r["hand"]: r for r in json.load(open(S3 / f32))["rows"]}
        for j, (model, src) in enumerate((("point", pt), ("hydro", d["hydro"][key]))):
            yy = (0.40 + B - D - 0.115 * j) / h
            xm = (x0 + 0.30 + (cw - 0.36) / 2 - 0.30) / W  # left of centre: room for the rho column
            for hh in ("C", "S", "U"):
                e = src.get(hh)
                tab[key][(model, hh)] = None if e is None else 100 * e["E"]
        # how much each morphology changes the contact-surface and the skeletal motion (mm, 7 mm; one hand each, so
        # the same under every task), under the E rows and aligned with them
        hd = d["tasks"]["pull"]["hands"]
        hdall = d["tasks"][key]["hands"]  # every hand's Delta_contact and Delta_skel
        for j, (lab, k_) in enumerate((("$\\Delta_\\mathrm{prox}$", "d_contact"), ("$\\Delta_\\mathrm{skel}$", "d_skel"))):
            yy = (0.40 + B - D - 0.115 * (j + 2) - 0.03) / h
            tab["delta", k_] = {hh: hd[hh][k_] for hh in ("C", "S", "U")}
            # Spearman rho of E with this quantity over the correlation's hands (Skeleton and CoDe = MO-Pad outside it), both contact
            # models in one value: each hand's E ranked within each model, the two ranks averaged (E's size differs
            # between the models, so pooling the raw errors would mix the models' scales into the ranking)
            pt_all = pt
            if key in ("dial", "pivot"):  # every hand on the 32 draws (fig4_sync's first32 holds R and U only)
                f32 = {"dial": "drake_e29z_point_first32.json", "pivot": "drake_e35_point_first32.json"}[key]
                pt_all = {r["hand"]: r for r in json.load(open(S3 / f32))["rows"]}
            hy = d["hydro"][key]
            ok = lambda src, hh: hh not in ("S", "C") and src.get(hh) and src[hh].get("E") is not None and hh in hdall
            hs = [hh for hh in hdall if ok(pt_all, hh) and ok(hy, hh)]
            mrank = (rankdata([pt_all[hh]["E"] for hh in hs]) + rankdata([hy[hh]["E"] for hh in hs])) / 2
            rho = spearmanr(mrank, [hdall[hh][k_] for hh in hs]).correlation
            tab[key][("rho", k_)] = rho
            # per contact model (user, 2026-11-28: no pooled ranks; point (hydro) like the E columns), * p < 0.05
            for mdl, src in (("pt", pt_all), ("hy", hy)):
                hm = [hh for hh in hdall if ok(src, hh)]
                r_ = spearmanr([src[hh]["E"] for hh in hm], [hdall[hh][k_] for hh in hm])
                tab[key][("rho_" + mdl, k_)] = (r_.correlation, r_.pvalue)
    fig.text(0.035 / W, (h - 0.74 - PH / 2 - ROW2 / 2) / h, "friction-effect distortion, $E$ (%)", rotation=90,
             fontsize=5.8, ha="center", va="center")
    mk = lambda c_, ms_, lab_: plt.Line2D([], [], ls="none", marker="o", ms=ms_, mfc=c_, mec="white", mew=0.4, label=lab_)
    handles = [mk(BLUE, 4.6, "CoDe (keeps the contact motion)"), mk(TEAL, 4.6, "Skeleton (keeps the skeleton)"),
               mk(AMBER, 4.6, "Coverage (keeps neither)"), mk("#a9a9a7", 3.2, "other redesigns"),
               plt.Line2D([], [], ls="none", marker="o", ms=3.4, mfc="none", mec=INK2, mew=0.6, label="point contact"),
               plt.Line2D([], [], ls="none", marker="D", ms=3.0, mfc="none", mec=INK2, mew=0.6, label="hydroelastic")]
    fig.legend(handles=handles, loc="center", bbox_to_anchor=(0.5, (h - 0.545) / h), ncol=7, frameon=False, fontsize=6.0,
               handletextpad=0.4, columnspacing=1.2, handlelength=1.8)
    save_figure(fig, Path(os.environ["FIG4_OUT"]) if os.environ.get("FIG4_OUT") else DEST / "fig4.pdf")
    plt.close(fig)
    print("fig4", h)
    pc = lambda v: "--" if v is None else f"{v:.0f}"
    rh = lambda v: f"${v:.2f}$".replace("-", "-")
    def rh2(t, k_):  # point (hydro), * for p < 0.05
        f = lambda rp: "$" + f"{rp[0]:+.2f}".replace("+0.", ".").replace("-0.", "-.") + ("^*" if rp[1] < 0.05 else "") + "$"
        return f"{f(t[('rho_pt', k_)])} ({f(t[('rho_hy', k_)])})"
    # Table II (user, 2026-12-01): each hand's changes, then per task how far its outcome is from O's under the same
    # command (task deviation, report/study3/data/outcome_dev.json, paper/figures/outcome_dev.py). The effect
    # error E, point and hydroelastic, and its correlations are Fig. 4's two rows.
    odj = json.load(open(S3 / "outcome_dev.json"))
    od, odh = odj["tasks"], odj["hydro"]  # point, hydroelastic (user, 2026-12-01: both in the table)
    lines = [r"\begin{table}[t]", r"  \centering", r"  \footnotesize", r"  \setlength{\tabcolsep}{5pt}",
             r"  \caption{Change from $O$ (mm) and task deviation from $O$ (\%) of the $7$\,mm redesigns, point (hydroelastic)}",
             r"  \label{tab:tasks}", r"  \begin{tabular}{lccc}", r"    \toprule",
             r"    & \ourmethod{} & Skel. & Cov. \\", r"    \midrule"]
    # Delta^base_c of the three named hands (sim/drake/anchor_f1.py deltas: mrmid_free, conv_e25, U)
    tab["delta", "d_mcp"] = {"C": 1.06, "S": 4.05, "U": 4.26}
    for lab, k_ in ((r"$\Dcon$ (mm)", "d_contact"), (r"$\Dmcp$ (mm)", "d_mcp"), (r"$\Dskel$ (mm)", "d_skel")):
        dd = tab["delta", k_]
        lines.append(f"    {lab} & " + " & ".join(f"{dd[hh]:.1f}" for hh in ("C", "S", "U")) + r" \\")
    lines.append(r"    \midrule")
    for key in ("pull", "acquire", "dial", "pivot"):
        dev = [f"{100 * od[key][hh]['dev']:.0f} ({100 * odh[key][hh]['dev']:.0f})" for hh in ("C", "S", "U")]
        dev[0] = rf"\textbf{{{dev[0]}}}"
        # the task named as in Fig. 4; its outcome is Fig. 4's, so not repeated (user, 2026-12-01)
        short = {"pull": "Power-grasp hold", "acquire": "Grasp acquisition", "dial": "Pad-turned dial",
                 "pivot": "Box pivot"}[key]
        lines.append("    " + short + " & " + " & ".join(dev) + r" \\")
    lines += [r"    \bottomrule", r"  \end{tabular}", r"\end{table}", ""]
    # Tables I and II merged into table() (user, 2026-12-01): the lines above are no longer written


# ------------------------------------------------------------------------------------------- Fig. 5 learned policies
def fig5():
    """Fig. 5: policies learned on O run unchanged on the 7 mm redesigns; the share of O's performance each keeps,
    per training seed (solid 20, hatched 21), with each task's governing quantity under its bars. Data:
    report/study4/data/rl_transfer.json (rl_sync.py) and fig4_sync.json (Delta_contact, Delta_skel)."""
    rl = json.load(open(ROOT / "report" / "study4" / "data" / "rl_transfer.json"))["tasks"]
    # the same policies run unchanged in Drake (rl_drake_sync.py): markers on each seed's bar (user, 2026-11-28)
    dk = json.load(open(ROOT / "report" / "study4" / "data" / "rl_drake_transfer.json"))["tasks"]
    d = json.load(open(S3 / "fig4_sync.json"))
    hd7 = d["tasks"]["pull"]["hands"]
    HC = {"C": BLUE, "U": AMBER, "S": TEAL}
    gov = {"walk": ("$\\Delta_\\mathrm{prox}$", {h: hd7[h]["d_contact"] for h in ("C", "S", "U")}),
           "relay": ("$\\Delta_\\mathrm{skel}$", {h: hd7[h]["d_skel"] for h in ("C", "S", "U")}),
           "cube": ("proximal shift", {"C": 1.0, "S": 4.0, "U": 4.0})}  # Delta d_p in mm (docs/experimental/pr_mr.md)
    # (user, 2026-12-02) the task's name only; where it touches is in the text
    cols = (("walk", "Cylinder rolling"), ("relay", "Fingertip dial"), ("cube", "Cube rotation"))  # names a reader
    # can picture (user, 2026-12-02); the code keeps walk / relay
    MAP = (("MRM", "C", "CoDe"), ("SK", "S", "Skel."), ("U", "U", "Cov."))  # CoDe = MO-Pad (2026-11-27)
    RHO = json.load(open(S3 / "rl_task_rho.json"))
    RHO_AT = {"walk": ("$\\Delta_\\mathrm{prox}$", "prox"), "relay": ("$\\Delta_\\mathrm{skel}$", "skel"),
              "cube": ("proximal shift", "dt")}
    from fig_cad import usd_render
    from PIL import Image as _Image
    CADD = ROOT / "paper" / "figures" / "cad"
    def key_left(path):  # sky gradient and ground behind the hand: keyed row by row against the left edge
        im = np.asarray(_Image.open(path).convert("RGB")).astype(float)
        bg = np.median(im[:, :24], axis=1)[:, None, :]
        a = np.clip((np.linalg.norm(im - bg, axis=2) - 10.0) / 12.0, 0.0, 1.0)[..., None]
        out = a * im + (1.0 - a) * 255.0
        rows, cols_ = np.where(a[..., 0] > 0.05)
        return out[max(rows.min() - 8, 0):rows.max() + 8, max(cols_.min() - 8, 0):cols_.max() + 8].astype(np.uint8)

    renders = {"walk": usd_render(CADD / "rl_walk_O.png"), "relay": key_left(CADD / "rl_relay_O.png"),
               "cube": usd_render(CADD / "rl_cube_O.png")}
    # two rows of bars (user, 2026-11-28): Isaac Lab, where the policies were trained, and the same policies run
    # unchanged in Drake (sim-to-sim; each task's pre-registered contact model: relay hydroelastic, cube point). Bars:
    # the mean over the policies trained on O for the task (user, 2026-11-28: deployment view, no seeds shown).
    PRIM = {"relay": "hydro", "cube": "point", "walk": "hydro"}  # the pre-registered primaries
    # (user, 2026-12-01) Drake under both contact models, one row each; the walk under point contact fails on O itself
    # (docs/experimental/pr_mr.md, sim-to-sim gate), so that panel is marked instead of drawn
    # (user, 2026-12-01) Drake under both contact models in one row: each hand's hydroelastic bar (solid) and point bar
    # (light) side by side (2026-12-02: point runs of the walk and relay with prism colliders, rl_drake_sync TAG_POINT)
    W1, h = 3.45, 2.16
    fig = plt.figure(figsize=(W1, h))
    aw, ih = 0.86, 0.42  # wider panels: four bar groups (O added, user 2026-12-02)
    BH, B0, B1 = 0.50, 0.22, 0.86  # bar-panel height; bottoms of the Drake and the Isaac Lab rows
    for i, (k, title) in enumerate(cols):
        x0 = 0.44 + i * (aw + 0.20)
        iax = fig.add_axes(((x0 - 0.06) / W1, (B1 + BH + 0.06) / h, (aw + 0.12) / W1, ih / h))
        iax.imshow(renders[k]); iax.set_aspect("equal"); iax.axis("off")
        # the object's motion in the task, drawn around it (located by its orange in the render)
        im_ = renders[k].astype(int)
        m_ = (im_[..., 0] > 170) & (im_[..., 1] > 95) & (im_[..., 1] < 215) & (im_[..., 2] < 140)
        ys_, xs_ = np.nonzero(m_)
        ox0, ox1, oy0, oy1 = np.percentile(xs_, 2), np.percentile(xs_, 98), np.percentile(ys_, 2), np.percentile(ys_, 98)
        ocx, ocy, ow = (ox0 + ox1) / 2, (oy0 + oy1) / 2, ox1 - ox0
        # thin dashed motion arrows on every task (user, 2026-12-02)
        mot = dict(arrowstyle="-|>", mutation_scale=5, lw=0.6, ls=(0, (2.2, 1.6)), color="#c0392b", shrinkA=0,
                   shrinkB=0, zorder=5)
        if k == "walk":  # the cylinder rolls along the pads (palm to the left, tips to the right), to and fro, above it
            y_ = oy0 - 0.10 * ow
            iax.add_patch(FancyArrowPatch((ox0 - 0.05 * ow, y_ + 0.06 * ow), (ox1 + 0.20 * ow, y_ + 0.20 * ow),
                                          **{**mot, "arrowstyle": "<|-|>"}))
        if k == "relay":  # the dial turns about its shaft: an arc over the far half of its top face
            iax.add_patch(FancyArrowPatch((ocx + 0.32 * ow, ocy - 0.02 * ow), (ocx - 0.32 * ow, ocy - 0.02 * ow),
                                          connectionstyle="arc3,rad=0.35", **mot))  # counterclockwise from above: the
            # fingertip pulls toward the MCP at +x, +y of the shaft; the camera sits at +x, +y, so the far side moves left
        if k == "cube":  # the task's positive turn: about world +z (up, palm-up hand), counterclockwise from above;
            # the camera looks along the face +y with +x (toward the tips) to the right, so the far side moves left
            # and the near side right
            iax.add_patch(FancyArrowPatch((ocx + 0.62 * ow, ocy - 0.25 * ow), (ocx - 0.62 * ow, ocy - 0.05 * ow),
                                          connectionstyle="arc3,rad=0.45", **mot))
            iax.add_patch(FancyArrowPatch((ocx - 0.55 * ow, ocy + 0.30 * ow), (ocx + 0.62 * ow, ocy + 0.05 * ow),
                                          connectionstyle="arc3,rad=0.45", **mot))
        iax.set_title(title, fontsize=6.0, pad=8, linespacing=1.0)
        # (user, 2026-12-03) each task's rho over the 7 mm redesigns with the motion at its contact
        # (report/study3/data/rl_task_rho.json, rl_task_rho.py)
        sym_, key_ = RHO_AT[k]
        r_ = RHO["tasks"][k]["rho"][key_]["rho"]
        iax.text(0.5, 1.0, f"$\\rho$({sym_}) = {r_:.2f}", transform=iax.transAxes, fontsize=5.2, ha="center",
                 va="bottom", color=INK2)
        for row, (b0, src) in enumerate(((B1, "isaac"), (B0, "drake"))):
            ax = fig.add_axes((x0 / W1, b0 / h, aw / W1, BH / h))
            if src == "isaac":
                vals = {hh: rl[k]["ratio"][hh] for hh, _, _ in MAP}
            else:
                vals = dk.get(k, {}).get("hydro", {}).get("ratio", {})
                vpt = dk.get(k, {}).get("point", {}).get("ratio", {})  # walk and relay point: the prism runs
            NS = int(os.environ.get("FIG_RL_NSEEDS", "0"))  # 2 until every task has five seeds (user, 2026-11-28)
            NS = int(os.environ.get("FIG_RL_NSEEDS", "0"))  # 2 until every task has five seeds (user, 2026-11-28)
            for j, (hh, hk, nm) in enumerate(MAP):
                v = vals.get(hh)
                if v and NS:
                    v = v[:NS]
                if v and NS:
                    v = v[:NS]
                if not v:
                    continue
                # task deviation (user, 2026-12-02: as Table I, lower is better): |score_H / score_O - 1| per training
                # seed, mean over the seeds
                dev = lambda r: float(np.mean(np.abs(np.asarray(r, float) - 1.0)))
                if src == "isaac":
                    ax.bar(j + 1, dev(v), width=0.6, color=HC[hk], alpha=0.9, lw=0, zorder=2)
                else:  # hydroelastic solid, point light, side by side
                    ax.bar(j + 1 - 0.16, dev(v), width=0.32, color=HC[hk], alpha=0.9, lw=0, zorder=2)
                    if vpt.get(hh):
                        ax.bar(j + 1 + 0.16, dev(vpt[hh]), width=0.32, color=HC[hk], alpha=0.35, lw=0, zorder=2)
            # O against the redesigns (user, 2026-12-02): a dashed rule, since O's bar has another reference
            ax.axvline(0.5, color="#9a9a98", lw=0.5, ls=(0, (2, 2)), zorder=1)
            if src == "isaac":  # O is the reference here
                ax.text(0, 0.03, "ref.", fontsize=4.8, ha="center", va="bottom", color="#8c8c8a")
            if src == "drake":  # O itself across simulators (user, 2026-12-02): |O's Drake score / its MJWarp score - 1|
                o_iso = dict(zip(rl[k]["seeds"], rl[k]["O"]))
                for c_, dx_, a_ in (("hydro", -0.16, 0.9), ("point", 0.16, 0.35)):
                    t_ = dk.get(k, {}).get(c_, {})
                    r_ = [so / o_iso[sd] for sd, so in zip(t_.get("seeds", []), t_.get("O_score", [])) if sd in o_iso]
                    if r_:
                        ax.bar(dx_, float(np.mean(np.abs(np.asarray(r_) - 1.0))), width=0.32, color="#8c8c8a", alpha=a_,
                               lw=0, zorder=2)
            ax.set_ylim(0, 1.25); ax.set_yticks([0, 0.5, 1.0])
            ax.set_yticklabels(["0", "50%", "100%"] if i == 0 else [], fontsize=5.6)
            ax.set_xticks(range(4)); ax.set_xlim(-0.6, 3.6)
            if row == 1:
                ax.set_xticklabels(["$O$"] + [nm for _, _, nm in MAP], fontsize=5.2)
                for lab_, c_ in zip(ax.get_xticklabels(), ["#6b6b69"] + [HC[hk] for _, hk, _ in MAP]):
                    lab_.set_color(c_)
            else:
                ax.set_xticklabels([])
            clean(ax)
            if i == 0:
                ax.text(-0.5, 1.2, {"isaac": "MJWarp (trained)",
                                    "drake": "Drake (sim-to-sim transfer)"}[src],
                        fontsize=5.6, ha="left", va="center", fontweight="bold", zorder=6,
                        bbox=dict(fc="white", ec="none", pad=0.6))
        # the governing quantities are in Table II and the text (user, 2026-11-28: none under the bars)
    fig.text(0.02 / W1, (B0 + B1 + BH) / 2 / h, "task deviation from $O$", rotation=90, fontsize=5.8,
             ha="left", va="center")
    save_figure(fig, DEST / "fig5.pdf")
    plt.close(fig)
    print("fig5", h)


# ------------------------------------------------------------------------------------------- command protocols
def fig_protocols():
    """The bias in the measured pad effect (pull-out, friction 1.3 -> 2.0, 7 mm) of CoDe and Coverage under each
    command the redesigns reuse, ordered by the sensing it needs: median and quartiles over placements, + overstating
    O's effect. Data: report/study3/data/table_signed.json (paper/figures/table_signed.py)."""
    pr = json.load(open(S3 / "table_signed.json"))["protocols"]
    cols = (("setpoint", "joint\nsetpoint", "none"), ("contact setpoint", "contact\nsetpoint$^{*}$", "none"),
            ("torque", "joint\ntorque", "joint torque"), ("touch", "close at\ntouch", "touch"),
            ("force", "contact\nforce", "pad forces"))
    W1, h = 3.45, 1.85
    fig = plt.figure(figsize=(W1, h))
    ax = fig.add_axes((0.60 / W1, 0.62 / h, (W1 - 0.68) / W1, (h - 0.72) / h))
    ax.axhline(0, color=INK, lw=0.6, zorder=1)
    for i, (key, lab, sense) in enumerate(cols):
        r, u = pr[key]["R"], pr[key]["U"]
        ax.plot([i, i], [100 * r["bias_median"], 100 * u["bias_median"]], color="#b5b5b2", lw=2.2,
                solid_capstyle="round", zorder=2)
        for d, c, dx in ((r, BLUE, -0.09), (u, AMBER, 0.09)):
            ax.plot([i + dx] * 2, [100 * d["bias_q25"], 100 * d["bias_q75"]], color=c, lw=0.7, zorder=3)
            ax.plot(i + dx, 100 * d["bias_median"], marker="o", ms=4.2, color=c, mec="white", mew=0.5, zorder=4)
        ax.text(i, -0.30, sense, transform=ax.get_xaxis_transform(), fontsize=5.4, color=INK2, ha="center",
                va="top")
    ax.set_xticks(range(len(cols))); ax.set_xticklabels([c[1] for c in cols], fontsize=5.8, linespacing=1.0)
    ax.set_xlim(-0.5, len(cols) - 0.5)
    ax.set_ylabel("bias in pad effect (%)", labelpad=1, fontsize=6.0)
    ax.tick_params(axis="x", length=0, pad=2)
    clean(ax)
    ax.text(-0.62, -0.30, "sensing:", transform=ax.get_xaxis_transform(), fontsize=5.4, color=INK2, ha="right",
            va="top")
    handles = [plt.Line2D([], [], ls="none", marker="o", ms=4, color=BLUE, label="CoDe"),
               plt.Line2D([], [], ls="none", marker="o", ms=4, color=AMBER, label="Coverage"),
               plt.Line2D([], [], color="#b5b5b2", lw=2.2, label="gap")]
    ax.legend(handles=handles, loc="upper right", frameon=False, fontsize=5.8, handletextpad=0.3, borderaxespad=0.1)
    save_figure(fig, DEST / "fig_protocols.pdf")
    plt.close(fig)
    print("fig_protocols", h)


# ----------------------------------------------------------------------------------------------------------- Table I
def table():
    """Table I, a simulator check (user, 2026-12-01): the effect distortion E of the three 7 mm redesigns in the
    power-grasp hold under interface changes other than Fig. 4's friction, in Isaac Lab (MuJoCo-Warp, point contact)
    and Drake. The Drake friction rows are Fig. 4's hold panels and the command protocols are in the text, so neither is
    here. No dagger marks (user, 2026-12-03). Data: report/study3/data/table_signed.json
    (paper/figures/table_signed.py; median |bias| reproduces each setting's E)."""
    t = json.load(open(S3 / "table_signed.json"))
    st = t["settings"]
    # (group, row label, setting); "friction softer pad": the friction change measured on a soft, thick pad, each hand
    # against O carrying the same pad
    # no crowned rows (user, 2026-12-01): a crowned surface moves the contact itself, what the design keeps; O's own
    # shape effect changes sign across placements (Drake e34), and the Isaac run kept O's flat placements (exp. 8)
    # each row by the change it makes: friction mu and contact stiffness k, the same friction range throughout;
    # "soft pad": a pad as soft as it is thick, against O carrying the same pad
    MU_ = r"$\mu$ $1.3\to2.0$"
    pr = t["protocols"]
    # deformable (FEM) pads in the one-finger hold (user, 2026-12-02): LUMO silicone tets on every hand, dt 2 ms;
    # report/study3/data/drake_fem_pad.json (sim/drake/two_pad_fem.py, docs/experimental/drake_fem_pad.md)
    fj = json.load(open(S3 / "drake_fem_pad.json"))["hands"]
    fem = {h: fj[n] for h, n in (("C", "mrmid_free"), ("S", "conv_e25"), ("U", "U"))}
    # (user, 2026-12-01) every simulator and contact model on the same friction change (the Drake rows are also Fig. 4's
    # hold), the other interface changes, and the other commands on the friction change (MuJoCo-Warp, but the
    # re-referenced setpoint, experiment 27, is Drake point; the reused setpoint is the first row of each simulator)
    groups = (("MJWarp, point contact", ((MU_, st["friction, Isaac point"]),
                                              (r"$k$ $2.5\to1$\,kN/m", st["stiffness, Isaac point"]),
                                              (MU_ + ", soft contact", st["friction softer pad, Isaac point"]))),
              ("Drake", ((MU_ + ", point", st["friction, Drake point"]),
                         (MU_ + ", hydroelastic", st["friction, Drake hydro"]),
                         (MU_ + ", soft contact, hydroel.", st["friction softer pad, Drake hydro"]),
                         (MU_ + ", deformable pad", fem))),
              ("Other commands, MJWarp", (("joint torque", pr["torque"]),  # touch-referenced closure dropped (user, 2026-12-03)
                                  ("matched contact force (oracle)", pr["force"]))))  # MuJoCo-Warp; the retargeted
    # setpoint (Drake, experiment 27) is in the text (user, 2026-12-01)

    def cell(d, hh):
        if hh not in d:
            return "--"
        v = f"{100 * d[hh]['E']:.0f}"
        v = rf"\textbf{{{v}}}" if hh == "C" else v
        return v  # no pair-count subscript (user, 2026-12-03, removed after adding it at s1v17)
    # one table for the three 7 mm redesigns (user, 2026-12-01: Tables I and II merged): what each changes from O (mm),
    # how it distorts the measured effect in the power-grasp hold (%), and how far its own outcome lies from O's in the
    # setpoint tasks of Fig. 4 (%, point (hydroelastic); report/study3/data/outcome_dev.json)
    fs4 = json.load(open(S3 / "fig4_sync.json"))["tasks"]["pull"]["hands"]
    dmcp = {"C": 1.06, "S": 4.05, "U": 4.26}  # sim/drake/anchor_f1.py deltas (mrmid_free, conv_e25, U)
    odj = json.load(open(S3 / "outcome_dev.json"))
    od, odh = odj["tasks"], odj["hydro"]
    HH = ("C", "S", "U")
    lines = [r"\begin{table}[t]", r"  \centering", r"  \footnotesize", r"  \setlength{\tabcolsep}{5pt}",
             r"  \caption{The $7$\,mm redesigns: change from $O$, effect distortion $E$ in the power-grasp hold, and task deviation of each setpoint task}",
             r"  \label{tab:robust}", r"  \begin{tabular}{lccc}", r"    \toprule",
             r"    & \ourmethod{} & Skel. & Cov. \\", r"    \midrule",
             r"    \multicolumn{4}{l}{\textbf{Change from $O$ (mm)}} \\"]
    for lab, vals in ((r"$\Dcon$", {h: fs4[h]["d_contact"] for h in HH}), (r"$\Dmcp$", dmcp),
                      (r"$\Dskel$", {h: fs4[h]["d_skel"] for h in HH})):
        lines.append(f"    \\quad {lab} & " + " & ".join(f"{vals[h]:.1f}" for h in HH) + r" \\")
    lines += [r"    \midrule", r"    \multicolumn{4}{l}{\textbf{Effect distortion $E$ (\%), power-grasp hold}} \\"]
    for g, rows_ in groups:
        lines.append(rf"    \multicolumn{{4}}{{l}}{{\emph{{{g}}}}} \\")
        for name, d in rows_:
            lines.append(f"    \\quad {name} & " + " & ".join(cell(d, hh) for hh in HH) + r" \\")
    lines += [r"    \midrule", r"    \multicolumn{4}{l}{\textbf{Task deviation (\%), Drake point (hydroelastic)}} \\"]
    for key, nm in (("pull", "Power-grasp hold"), ("acquire", "Grasp acquisition"), ("dial", "Pad-turned dial"),
                    ("pivot", "Box pivot")):
        dev = [f"{100 * od[key][h]['dev']:.0f} ({100 * odh[key][h]['dev']:.0f})" for h in HH]
        dev[0] = rf"\textbf{{{dev[0]}}}"
        lines.append(f"    \\quad {nm} & " + " & ".join(dev) + r" \\")
    lines += [r"    \bottomrule", r"  \end{tabular}", r"\end{table}", ""]
    (MS / "sections" / "table_robust.tex").write_text("\n".join(lines))
    print("\n".join(lines))


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    for name, fn in (("fig2", fig2), ("fig3", fig3), ("fig4", fig4), ("fig5", fig5), ("protocols", fig_protocols), ("table", table)):
        if which in (name, "all"):
            fn()
