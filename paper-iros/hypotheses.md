# Hypothesis register — Stay in Touch

Status: open / supported / refuted / conditional. Evidence points to `docs/experimental/stay_in_touch/` and the logs
named there. A status changes only with a dated entry.

| ID | Hypothesis | Status | Evidence (date) |
|---|---|---|---|
| H1 | Nonphysical penetration in the existing CoDe rollouts concentrates at pad edges and the PIP gap rather than on pad faces. | open, partly informed | walk policy O s20 in MJWarp: pads > 1 mm in 53% of steps, PIP four-bar bar capsules > 0.2 mm in 29%, every episode has rigid intrusion; face vs edge not yet split; solver softness vs geometry not yet separated (2026-12-09) |
| H2 | Under point contact, sharp pad edges, not the gap itself, produce rigid-intrusion violations when an object crosses between pads. | supported (benchmark, Drake) | Phase II stage 1: point/cylinder/sharp edges, roll: C4 (3.4–3.5 mm through a 3 mm pad) for every gap >= 5 mm; the same with a 1.5 mm edge round: C1 at every gap (2026-12-09) |
| H3 | Edge rounding alone removes the edge-crossing violations (falsification branch of the charter). | supported for G < 2 rho (benchmark, Drake point) | as H2; open in MJWarp |
| H4 | Gaps wider than about the object's diameter cause violations that rounding does not remove (the object drops between the pads and is driven into a pad's side). | conditional | G >= 18 mm, rho 10 mm, slide: C4 in point and hydro with or without rounding; physical wedge-lock also occurs there (climb condition fails at mu 0.5), so trapping is partly genuine (2026-12-09) |
| H5 | The violations are insensitive to timestep in the tested range (1 ms vs 0.25 ms). | supported (benchmark, Drake) | stage 1: classes unchanged between dt 1e-3 and 2.5e-4 (2026-12-09) |
| H6 | A convex-prism collision representation of the object removes the edge violations (collision-representation fix instead of morphology). | conditional | removes them in rolling, not in sliding at G 12 (C3 2.4 mm) (2026-12-09) |
| H7 | Hydroelastic contact softens edges too much (excess sink at edges and pad sides) rather than too little. | supported (static, Drake) | contact_press.py: hydro sinks through the pad at its corner under 1 N (FEM reference 0.52 mm) (2026-12-09) |
| H8 | The CFL's smaller extension gap (CoDe 12 mm vs fixed-axis bound 24 mm at t 7 mm, q_req 120) keeps G below the object-diameter threshold of H4 for objects the finger handles. | open | gap table 2026-12-09 |
| H9 | Policies trained per morphology differ in S_valid more than in S_task. | open | Phase VI |
| H10 | The walk policy's success depends on soft-contact penetration (it would fail under stiffer contact). | supported, confounded | 2x substeps alone: intrusions stay (36%), walk 493 mm; stiffer contact + 2x substeps: intrusions 2%, walk 0 mm, 12 drops. Out-of-distribution dynamics not excluded: needs a policy retrained under stiff contact (2026-12-09) |
| H11 | In the training contact model, pad-face overlap is load-driven and geometry-independent; rigid intrusion needs geometric access to the joint structure. | supported (MuJoCo benchmark) | overlap 0.5/1.4/2.7 mm at 1/3/6 N at every gap and edge; intrusion only at gaps >= 18 mm (3 N), >= 12 mm sliding at 6 N (2026-12-09) |
| H12 | A closed gap needs less numerical effort to stay within the allowances. | supported (MuJoCo benchmark) | gaps <= 12 mm rounded: none from 2x cost; 24 mm sharp: intrusion at 4x with the stiffest contact (2026-12-09) |
| H1' | (revises H1) Audit violations are pad-face overlap (97% away from pad ends; pads already crowned) and joint-link intrusion at 100-116 deg PIP flexion, where the four-bar bars leave the pads' envelope. | supported (one policy) | 2026-12-09 |
