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
