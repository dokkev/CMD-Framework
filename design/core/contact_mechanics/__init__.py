"""Analytical contact representation (SiT Study 0 §7b, the foundation for morphology design): static,
simulator-independent.

- :mod:`foundation` — the continuous reference: a unilateral elastic (Winkler) foundation on the pad's physical face
  (``core.contact_surface.face_height``), p = k_a [delta]_+, pressed by a rigid indenter (flat block, cylinder,
  sphere) at a small tilt; the resultant wrench, preload equilibrium, and stiffness.
- :mod:`discrete` — a finite set of independent normal contact springs: the generalized stiffness
  K = sum_i k_i b_i b_i^T in (d, alpha_x, alpha_y), its Schur reduction at fixed preload (the stiffness-weighted
  spatial variance), and the continuous foundation's moments for comparison.

Conventions (pad frame, mm in, SI out where named): x along the pad's length, y across, z the pad's outward normal.
Generalized displacement u = (d, alpha_x, alpha_y): d the indenter's approach (positive into the pad), alpha small
rotations of the indenter about x and y through the reference point o = (x_o, y_o, 0). Local compression of a point
at (x, y) on a flat face: delta = d - alpha_x (y - y_o) + alpha_y (x - x_o). The generalized force conjugate to u is G = (F_z, -M_x, -M_y), M the
contact moment on the indenter about o; K = dG/du is symmetric positive semidefinite for a fixed active set. Assumptions are stated in each module; none of this is a constitutive model of an elastomer.
"""
