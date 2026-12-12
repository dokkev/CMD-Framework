# SiT Study 0 supplementary: analytical contact representation (derivations, verification)

Supplementary to [Study 0 §7b](../study0/study0.md) (formerly Study 2A–2C, moved 2026-12-11: the analytical results
are a foundation for morphology design, not a contribution). Further analytical work only when a design decision needs it.

# (former title) SiT Study 2A–2B: analytical contact representation (record)

2026-12-11. The analytical-first stages of Study 2 ([plan](study2_working.md)). Code
`design/core/contact_mechanics/` (`foundation.py`, `discrete.py`), tests `design/tests/test_contact_mechanics.py`,
script `design/scripts/stay_in_touch/study2_sparse_representation.py`, data `report/SiT/data/study2_analysis/sparse_representation.json`,
figure `../figures/study2/figA_sparse_representation.png`. Levels kept apart: analytical reference (stated
assumptions) — numerical distributed-contact reference (hydroelastic) — physical reference (none yet).

## 2A. Continuous reference: unilateral Winkler foundation

**Model.** On the pad's physical face h(x, y) (SSoT `face_height`), a rigid indenter with height profile s(x, y)
above its lowest point, approach d and small rotations (alpha_x, alpha_y) about o:

  delta(x, y) = h + d - s - alpha_x (y - y_o) + alpha_y (x - x_o),   p = k_a [delta]_+,
  F = int p n dA,   M_o = int (r - o) x p n dA.

Assumptions: no lateral coupling in the material (Winkler); compression along the mounting normal z (small slopes);
rigid indenter; small rotation; normal traction only (vertical on the projected area by default; along the face normal
with the face's area as an option). Not a constitutive model of silicone or TPU.

**Closed forms (unit tests).** Force = k_a x overlap volume: sphere F = k_a pi d^2 (R - d/3); cylinder of length l,
F = k_a l [R^2 acos((R - d)/R) - (R - d) sqrt(2Rd - d^2)]. Flat block of footprint W x L in full contact:
K_n = k_a W L, K_theta = k_a W L^3 / 12 = K_n L^2 / 12. Tilted past lift-off (partial contact): a triangular wedge of
length c with F = k_a W theta c^2 / 2, the load at c/3 from the low edge, CoP = L/2 - c/3. Lift-off tilt:
theta* = d_0 / (L/2), d_0 = F / (k_a W L). All reproduced to the stated tolerances (tests).

**Preload sets the regime.** For the 16 x 16 mm block at k_a = 1e9 Pa/m (the Newton and Drake pad stiffness per unit
area), theta* = 0.056 deg at 2 N and 0.14 deg at 5 N. Every tilt studied in S2-29/S2-30 (0.25–4 deg) lies in partial
contact: the full-contact K_theta = K_n L^2/12 does not describe them. The moment a tilted face carries at a given
preload is set by how the active region shrinks (the positive part), not by the second moment of the whole face.

**Against the numerical references** (CoP across the tilt axis, block 16 mm, tilt about x, 0.25/0.5/1/2/4 deg):

| Pad | F (N) | Winkler (analytic) | Drake hydroelastic | MuJoCo point, Drake-calibrated, ramped (S2-35) |
|---|---|---|---|---|
| C | 2 | -0.10 -0.19 -0.39 -0.78 -1.54 | -0.12 -0.21 -0.35 -0.82 -1.63 | 0.00 0.00 0.00 -0.87 -1.74 |
| F | 2 | -4.58 -5.33 -5.87 -6.26 -6.54 | -2.93 -4.06 -5.00 -5.53 -6.14 | -3.50 -7.02 -7.02 -7.02 -7.01 (multi-CCD on) |
| flat | 2 | -5.51 -6.25 -6.77 -7.14 -7.40 | -3.56 -4.51 -5.56 -6.41 -6.86 | -4.53 -7.96 -7.92 -7.84 -7.67 |
| W | 2 | -1.22 -2.39 -4.34 -5.90 -6.86 | -0.99 -2.08 -3.80 -5.21 -5.86 | -1.16 -2.32 -4.33 -5.90 -6.91 |
| bump | 2 | -1.21 -2.37 -4.21 -5.79 -6.82 | -1.09 -2.15 -3.86 -5.21 -5.78 | -1.59 -3.19 -5.22 -6.60 -7.09 |

C: all three agree (curvature moves the support). W and bump: point contact follows the Winkler reference closely
(W within 0.1 mm); Drake sits 0.2–1.0 mm further inward. Flat and F: Drake sits 1–2 mm further inward than Winkler,
also when tilting along the pad's length, away from its side faces (flat, 2 N: Winkler 5.48 6.22 6.74 7.11 7.37,
Drake 4.66 5.60 6.33 6.74 6.93 mm): Drake's hydroelastic is not a Winkler foundation in this shallow, partial-contact
regime; the origin is not identified (open).

## 2B. Ideal sparse representation

**Discrete model.** Independent normal springs f_i = k_i [delta_i]_+ at (x_i, y_i), parallel normals,
delta_i = b_i . u with b_i = (1, -(y_i - y_o), x_i - x_o). Generalized force G = sum f_i b_i = (F_z, -M_x, -M_y),
stiffness K = sum k_i b_i b_i^T for a fixed active set. At fixed preload (d free) the rotational stiffness is the Schur
complement K_aa - K_ad K_dd^-1 K_da = sum k_i (r_i - r_bar)(r_i - r_bar)^T with r = (-y, x): the stiffness-weighted
spatial covariance of the contact locations, independent of o (tests: finite differences, reference-point invariance).
Zeroth moment = normal stiffness; first moment = where the load centres; second moment = rotational stiffness in full
contact. Two equal springs at the 2-point Gauss–Legendre nodes +-L/(2 sqrt 3) reproduce a uniform strip's normal and
rotational stiffness exactly; one central point has none.

**Preload and partial contact (equal total stiffness k_a A).** CoP RMS error against the continuous reference over
0.25–4 deg:

| Representation | Full-contact K_rot / continuous | CoP RMS, 2 N (mm) | CoP RMS, 5 N (mm) |
|---|---|---|---|
| 1 centre | 0 | 6.62 | 5.86 |
| 2 Gauss (+-L/2 sqrt 3) | 1.00 | 2.08 | 1.56 |
| 2 edges (+-L/2; where multi-CCD puts a flat face's contacts, S2-31) | 3.00 | 1.57 | 2.48 |
| 4 uniform | 0.94 | 0.87 | 0.55 |
| 8 uniform | 0.98 | 0.20 | 0.10 |
| 16 uniform | 1.00 | 0.05 | 0.03 |
| 2 x 2 Gauss (2D) | 1.00 | 2.08 | 1.56 |

Reading: matching the second moment (Gauss nodes) is exact only before lift-off (below 0.06–0.14 deg here) and then
caps the CoP at the nodes (4.6 mm): the positive part moves the support, so a fixed quadrature built for full contact
fails once contact is partial. Placing the points at the edges (multi-CCD) triples the rotational stiffness but lets
the CoP reach the edge. Uniform coverage of the support converges as roughly N^-2 (4: 0.87, 8: 0.20, 16: 0.05 mm).
What preserves the preload-dependent wrench is coverage of the region that can become active, at a density set by the
tolerated CoP error — not contact count, and not matching one moment.

**Design principle (analytical, to be validated).** For a face that must carry tilt moments at modest preload, the
contact representation needs support points spread over the whole potentially active area at a pitch of about L/8
(CoP error < 0.2 mm for a 16 mm face); a single point or the face's corners alone misrepresent rotational support even
when the normal stiffness is calibrated. This is consistent with S2-30/S2-35 (W and bump, whose features give points
at 3.8–4 mm pitch, track the references best) and is a prediction, not yet a validated design rule: realizability by
the collision pipeline (2E) and the morphology's own feature constraints (2D) are separate questions.

## 2C. Wrench capability of generated and continuous contact sets

Code `design/core/contact_mechanics/capability.py` (static LP; friction pyramid, m = 16 generators; optional explicit torsion |tau| <= mu_t f_n), tests in `test_contact_mechanics.py` (single contact mu Fn and the inscribed bound between generators; a ring's torsion mu Fn r and bending Fn r; a uniform disk's torsion between 2/3 mu Fn R and mu Fn R; wedge self-locking). Script `design/scripts/stay_in_touch/study2_capability.py`; data `report/SiT/data/study2_analysis/capability_generated_contacts.json`. Preload 5 N, mu 1.3 (the pad's). Normalised: mu = Ft/Fn, r = M/Fn [mm]; pure capacities (the other tangential and moment components held at zero). Capability lets the normal forces redistribute freely; it is what unilateral contact and friction admit, not what a compliance law generates (response, 2A/2B).

| Contact set | n | mu_x | mu_y | r_Mx | r_My | r_Mz | r_Mz with condim-4 torsion (mu_t 3 mm) |
|---|---|---|---|---|---|---|---|
| generated: C mccd0 sphere | 1 | 1.30 | 1.30 | -0.00 | -0.00 | -0.00 | 3.00 |
| generated: C mccd0 cylinder_across | 1 | 1.30 | 1.30 | -0.00 | -0.00 | -0.00 | -0.00 |
| generated: C mccd0 cube | 1 | 1.30 | 1.30 | -0.00 | -0.00 | -0.00 | 3.00 |
| generated: C mccd1 sphere | 1 | 1.30 | 1.30 | -0.00 | -0.00 | -0.00 | 3.00 |
| generated: C mccd1 cylinder_across | 2 | -0.00 | 1.35 | 0.44 | 0.00 | 0.00 | 0.28 |
| generated: C mccd1 cube | 4 | 1.30 | 1.35 | 0.44 | 5.00 | 6.36 | 9.29 |
| generated: F mccd0 sphere | 1 | 1.30 | 1.30 | -0.00 | -0.00 | -0.00 | 3.00 |
| generated: F mccd0 cylinder_across | 1 | 1.30 | 1.30 | -0.00 | -0.00 | -0.00 | -0.00 |
| generated: F mccd0 cube | 1 | 1.30 | 1.30 | -0.00 | -0.00 | -0.00 | 3.00 |
| generated: F mccd1 sphere | 1 | 1.30 | 1.30 | -0.00 | -0.00 | -0.00 | 3.00 |
| generated: F mccd1 cylinder_across | 2 | 1.30 | 1.30 | 7.02 | 0.00 | 9.13 | 12.13 |
| generated: F mccd1 cube | 4 | 1.30 | 1.30 | 5.00 | 5.00 | 9.19 | 12.19 |
| generated: flat mccd0 sphere | 1 | 1.30 | 1.30 | -0.00 | -0.00 | -0.00 | 3.00 |
| generated: flat mccd0 cylinder_across | 1 | 1.30 | 1.30 | -0.00 | -0.00 | -0.00 | 3.00 |
| generated: flat mccd0 cube | 4 | 1.30 | 1.30 | 5.00 | 5.00 | 9.19 | 12.19 |
| generated: W mccd0 sphere | 4 | 1.40 | 1.60 | 2.86 | 2.11 | 3.91 | 7.57 |
| generated: W mccd0 cylinder_across | 5 | 1.70 | 1.36 | 7.60 | 0.82 | 10.42 | 14.43 |
| generated: W mccd0 cube | 6 | 6.71 | 1.47 | 3.80 | 4.45 | 8.11 | 11.94 |
| generated: bump mccd0 sphere | 2 | 1.43 | -0.00 | -0.00 | 1.77 | -0.00 | 5.69 |
| generated: bump mccd0 cylinder_across | 10 | 1.77 | 1.52 | 8.00 | 1.55 | 22.89 | 28.00 |
| generated: bump mccd0 cube | 6 | 1.30 | 1.30 | 4.00 | 2.00 | 5.80 | 8.80 |
| flat continuous footprint: cylinder_across | grid | 1.30 | 1.30 | 8.00 | 5.00 | 12.10 | – |
| flat continuous footprint: cube | grid | 1.30 | 1.30 | 5.00 | 5.00 | 9.19 | – |
| own face, Winkler active region: C sphere (22.6 mm2) | 2260 pts | 1.31 | 1.32 | 2.35 | 2.85 | 4.06 | – |
| own face, Winkler active region: C cylinder_across (25.2 mm2) | 2516 pts | 1.34 | 1.37 | 3.95 | 1.86 | 5.30 | – |
| own face, Winkler active region: C cube (50.0 mm2) | 5000 pts | 1.31 | 1.32 | 2.45 | 5.00 | 8.40 | – |
| own face, Winkler active region: F sphere (24.8 mm2) | 2480 pts | 1.30 | 1.30 | 2.75 | 2.75 | 3.61 | – |
| own face, Winkler active region: F cylinder_across (40.6 mm2) | 4056 pts | 2.38 | 5.16 | 7.15 | 1.35 | 19.86 | – |
| own face, Winkler active region: F cube (100.0 mm2) | 10000 pts | 1.30 | 1.30 | 4.95 | 4.95 | 8.59 | – |
| own face, Winkler active region: flat sphere (24.8 mm2) | 2480 pts | 1.30 | 1.30 | 2.75 | 2.75 | 3.61 | – |
| own face, Winkler active region: flat cylinder_across (41.6 mm2) | 4160 pts | 1.30 | 1.30 | 7.95 | 1.25 | 10.34 | – |
| own face, Winkler active region: flat cube (100.0 mm2) | 10000 pts | 1.30 | 1.30 | 4.95 | 4.95 | 8.59 | – |
| own face, Winkler active region: W sphere (21.4 mm2) | 2144 pts | 4.08 | 4.44 | 3.88 | 3.26 | 13.59 | – |
| own face, Winkler active region: W cylinder_across (24.8 mm2) | 2478 pts | 4.15 | 5.74 | 8.21 | 2.75 | 48.88 | – |
| own face, Winkler active region: W cube (23.3 mm2) | 2334 pts | 6.91 | 5.38 | 4.95 | 5.08 | 26.67 | – |
| own face, Winkler active region: bump sphere (18.2 mm2) | 1820 pts | inf | inf | inf | inf | inf | – |
| own face, Winkler active region: bump cylinder_across (22.9 mm2) | 2288 pts | inf | inf | inf | inf | inf | – |
| own face, Winkler active region: bump cube (21.7 mm2) | 2168 pts | inf | inf | inf | inf | inf | – |

Reading. A single contact (C, F with multi-CCD off) has no bending or torsion capability; its only torsion is MuJoCo's explicit torsional friction (r = mu_t = 3 mm). Multi-CCD's four corner contacts on a flat face give the full capability of the footprint (cube: r_Mx 5.0, r_Mz 9.19 mm, as the continuous footprint) — capability follows the contacts' convex hull — while their response is three times too stiff (2B): capability and response give different verdicts on the same contact set. On the structured faces the own continuous surface has inclined normals: W's crest flanks raise the tangential and torsional capability far above a flat face's (mu_eff 4–7, r_Mz 14–49 mm), and bump's sphere flanks (up to 45 deg) with mu 1.3 self-lock (unbounded under a rigid capability model; a compliant pad bounds it). The generated W contacts keep the tangential capability (cube mu_x 6.71 vs 6.91) but carry a third of the face's torsion (8.1 vs 26.7 mm). Wedging is an interlock between object and features: useful grip, and a source of lodging and impact-capture (S2-31, S2-35) — the same geometry.
