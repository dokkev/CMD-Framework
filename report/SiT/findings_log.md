# SiT cross-study findings log (Studies 2 and 3)

What happened, where it came from, and what it means for the contact interface. Status: open / supported /
contradicted / resolved. Evidence levels kept apart: observation, numerical reproduction, mechanistic hypothesis,
physical validation, design implication. Older entries: [hypotheses.md](hypotheses.md) (H1–H21).

| # | Observation | Origin | Evidence | Hypothesis | Follow-up | Design implication | Status |
|---|---|---|---|---|---|---|---|
| F1 | A rolled cylinder (R 15 mm, 1–2 N, 20 mm/s) stays in steady contact on C, F, W, bump and the flat box, multi-CCD off or on | Study 2 | S2-18; native CPU MuJoCo 4.1 | – | Q7: do learned policies roll rather than slide? | Rolling the walk's cylinder is not where the pads differ in reliability | supported (one speed, two loads) |
| F2 | Sliding loses support 3–6% of the time and transmits 0.69–0.78 of μN, on every pad, for 1–8 active contacts; it grows with speed (none at <= 5 mm/s) and falls with load | Study 2 | S2-18, S2-19 (speed x object x contacts x multi-CCD), ablation | a velocity-dependent artefact of the soft convex contact model during slip (not tested) | Q7; mechanism not pursued unless Study 3 shows sliding at these speeds | Pad morphology cannot fix sliding reliability in this contact model | supported; contradicts the earlier reading (S2-17) that multi-contact faces cause the hop |
| F3 | Multi-CCD's better static fidelity survives calibration and held-out objects for C and F (held-out RMS 0.23 → 0.15, 0.34 → 0.13 mm), matching the flat box | Study 2 | S2-20; native CPU vs Newton hydro reference | – | Drake reference (Q9) to separate model agreement from implementation | Multi-CCD ON is the candidate for smooth curved pads | supported (model agreement, not physical validation) |
| F4 | On W, multi-CCD ON with a slightly softer contact (tc >= 12.5 ms) lets a cube or bar starting within 0.3 mm of the crests lodge 1.4–2.3 mm deep, load-independent; OFF never | Study 2 | S2-21 | multi-CCD contact generation between a flat face and small crest hulls at onset (not tested) | Q8: does it occur in learned W manipulation? | W should not be trained with multi-CCD ON near the training stiffness; W + OFF is the safer pairing | supported (static press) |
| F5 | Native CPU MuJoCo 4.1 reproduces the Newton/MuJoCo-Warp nominal static errors (C 0.37/0.23, F 0.48/0.26 mm OFF/ON) | Study 2 | S2-20 vs S2-15 | – | – | Coupon results do not depend on Newton's conversion | supported |
| F6 | Newton hydroelastic depths vary up to 0.047 mm between GPU runs of one environment | infrastructure | environment migration check (2026-12-11, commit 5001395) | GPU atomics | – | Hydro reference carries a ~0.05 mm floor | supported |
