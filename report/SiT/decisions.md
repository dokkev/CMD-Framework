# Research decision log — Stay in Touch

- **2026-12-09 — Scope.** The user's directives (three messages) and figure blueprint set the track: fixed CoDe CFL hand,
  pad morphologies varied, nonphysical penetration the primary target, simulation-only. The 2026-12-08 design-GUI scope
  is superseded. The workspace stays `paper-iros/` (the IROS paper's folder from the split).
- **2026-12-09 — Penetration spec v1 fixed before comparisons** (`penetration_spec.md`): eps_pad 1.0 mm from the FEM pad's
  measured edge sink under 1 N (0.52 mm) with margin; eps_rigid 0.2 mm.
- **2026-12-09 — Benchmark metric changed before any morphology comparison.** The first gap-traverse metric (sink below
  the rigid-geometry path) mixed genuine trapping (a wedge that cannot be climbed) with penetration. Replaced by the
  analytic overlap per component (`sim/drake/sit_analyze.py`), the spec's classes. No morphology result had been
  compared with the old metric.
- **2026-12-09 — A static finding retracted.** The flat-face-on-pad-corner case of `contact_edge_map.py` first showed
  30–60 deg normal errors; the cube's tilt had the wrong sign. With it fixed, point and hydro get the direction right
  (<= 1.5 deg). Not a finding.
- **2026-12-09 — Drake first for the benchmark, MJWarp for the audit.** The benchmark's FEM reference exists only in Drake;
  the policies were trained in MJWarp, so the audit runs there. The benchmark is repeated in MJWarp before any claim
  about the training simulator.
- **2026-12-09 — Story revised to the evidence.** The Drake sharp-edge artifact does not occur in the training contact
  model (MuJoCo): its pads are crowned and its cylinder-box contact is correct. The paper's mechanism is therefore
  load-driven pad-face overlap (contact model) plus intrusion where the pad envelope lets the object reach the joint's
  rigid structure (geometry): the gap near extension and the bars in deep flexion. Edge rounding stays as a
  contact-model-dependent rule.
- **2026-12-09 — Counterfactual control added before claiming dependence:** substeps doubled with the contact unchanged.
- **2026-12-09 — Review loop plateau at v1/v2 (mean 4.67).** All reviewers ask for the per-morphology RL (Fig. 5) and a
  policy retrained under stiff contact; both need GPU training and morphology assets (next block).
- **2026-12-09 — Story stays the charter's (user: "예전에 내가 준 프롬프트").**
  - The paper keeps the original directives: fixed hand, contact morphology as the lever, RQ1–RQ4, five figures.
  - It does not become a morphology-plus-contact-calibration paper.
  - Where the evening's results go:
    - RQ1 (mechanism): off-pad vs through-pad.
    - RQ2 (morphology): the joint-surface comparison and the full-hand cover OC (continuous pad = M3, covered bars).
    - RQ3 (sensitivity to settings): the pad-only stiffening contact calibrated to the FEM pad (E12). It is not a second remedy.
    - RQ4 (learning): the O vs OC policies.
- **2026-12-09 — Thesis fixed (user).**
  - The thesis: a continuous contact interface prevents the unrealistic-contact shapes, and the CFL makes it realizable.
  - The section's fixed-axis variants (pad-void-pad, pad-rigid-pad) serve as the argument for the CFL, not as
    morphologies of the fixed hand.
  - Two caveats stay in the paper:
    - deep flexion needs the bars covered;
    - through-pad overshoot remains a contact-model effect (RQ3).
- **2026-12-09 — Studies SiT 0–4 (user).** The studies are SiT 0 (contact mechanics), SiT 1 (three joint surfaces),
  SiT 2 (full hand and policies), SiT 3 (sensitivity) and SiT 4 (real hardware, added by the user).
  - The SSoT's hardware exclusion is lifted for SiT 4.
  - Real-world claims wait for its data.
- **2026-12-09 — SiT 4 / SiT 5 split (user).**
  - SiT 4 covers fabrication and operation plus the measured pad compression. The pads are fabricated anyway.
  - SiT 5 is sim-to-real transfer, as a reach goal.
  - Without SiT 5, the paper claims simulation fidelity and realizability, not transfer.

- **2026-12-11 — Study 1 promoted (user).** Continuous contact coverage and load paths (formerly Part I) is a formal study in `study1/`. Core scripted simulation, load-conditioned and controlled-load results, hand computational cost and mechanical bridge analysis are consolidated. Original experimental records and shared data remain intact. Mechanical closure is still pending; this is not a claim of completed physical validation or RL fidelity. Contact representation and learning-driven validation remain exploratory. Historical SiT 0–5 names remain traceable; manuscript and SSoT are unchanged.

- **2026-12-11 — Study 0 formalized (user).** Contact mechanics and numerical representation are the foundation for Study 1 (coverage) and planned Study 2 (representation). Separate contact generation from force resolution; derive single-contact relaxation and qualify multi-contact, stability and pipeline-specific observations. Native MJWarp/CPU MuJoCo and Newton external contacts are not interchangeable. Consolidate existing evidence, record targeted diagnostic closure; no new experimental claims. Manuscript and historical study IDs unchanged.

- **2026-12-11 — Planned Studies 2–4 (user).** Add concise research questions and desired observations for contact representation, learning-driven reliability, and physical realization/validation. Leave protocols and conclusions open, with original exploratory records preserved. Policy sim-to-real transfer remains a reach goal. No promotion of unvalidated results.

- **2026-12-11 — Study 4 scope revised (user).** Study 4 evaluates manipulation capability through simulation-based RL; Study 3 evaluates contact reliability. Share training runs and trajectories where appropriate. Move the planned physical verification into Study 1 (bridge fabrication, loading, operation/ROM) and Study 2 (pad response and physical fidelity). Hardware manipulation and actual learned-policy transfer remain reach goals. No real-world manipulation claim without hardware evidence. Historical identifiers and manuscript/SSoT remain unchanged.

- **2026-12-11 — Numerical stability measurement and the Study 2–3 loop (user).** Study 0 defines numerical stability as separate measurands (force fluctuation, contact chatter, contact count variation, unintended contact loss, force and velocity spikes, divergence), recorded per physics substep; no single score. Study 2 establishes which events are numerical artifacts in controlled experiments with a known physical response (constant-load indentation, step loading, sliding, rolling, seam traversal, opposing contacts, moving articulation) and fixes thresholds from that evidence before the final RL comparison. Studies 2 and 3 iterate (design, discover, diagnose and redesign, validate); discovery and validation trajectories stay separate. The missing B-set finger-walk training configurations are an engineering prerequisite for Studies 3–4. Core question: what makes a contact numerically unreliable, and how can physical design prevent it?

- **2026-12-11 — SiT Study 2 formalized (user).** Question: how does contact morphology affect how faithfully and reliably physical contact can be represented by an inexpensive contact model? Primary design: 2 × 3, convex (B-set half-ellipse), rounded flat (ellipse 6) and sine-wave (V1W) × point contact and hydroelastic; hydroelastic is a comparison model, not ground truth. Matched envelope, thickness, backing, object, friction, loads, timestep and hardware; morphology itself documented, not equalized. Nominal and calibrated point contact (sphere, centre, 5 N against the same morphology's hydroelastic, frozen), stiffness sensitivity. Shared controlled suite with free-object and constrained fixtures that do not cancel tangential load; measurands R1 fidelity, R2 reliability/stability (SiT Study 0 §9, per substep), R3 computation. Existing results kept as primary, supporting or exploratory evidence (A5–A7, Track B, C2/C2b, V1W, E1–E3); Track B to be reanalysed against each texture's own hydroelastic. First milestone: structure, evidence inventory and the minimum additional experiments. VBD and RL out of scope; manuscript and SSoT unchanged.

- **2026-12-11 — Robot-facing results (user).** Stay in Touch is a robot paper, not a contact-mechanics paper: every study must end in a result intuitive to robotics readers, stated in hand terms (grasp, push, roll, slip, what the object touches, what the policy does); contact-level quantities explain it. Recorded in the north-star's study priorities with the result each study must yield, the SiT README and the Study 2 formulation (§5b).

