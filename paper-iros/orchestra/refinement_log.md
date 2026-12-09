# Refinement log (Stay in Touch)

| Version | Commit | Overall (r1, r2, r3) | Outcome |
|---|---|---|---|
| v0 | 233340b | 4, 5, 3 | baseline. Shared: M0-M3 not tested in the training simulator; Drake benchmark disconnected from the MJWarp audit; soft contact vs geometry not separated; allowances not stated |
| v1 | 9dfb4b5 | 4, 5, 5 | accepted (mean up): counterfactual, pad-edge split, benchmark in the training contact model, effort figure. Remaining: Fig. 5 (RL per morphology) missing; counterfactual confounded (substeps and stiffness together); simulators mixed; allowance vs load |
| v2 | 778fcbe | 5, 4, 5 | plateau (mean = v1): substeps-only control, tolerance sensitivity. Remaining (all three): Fig. 5 RL per morphology; a policy retrained under stiff contact as control. r3: intrusions in a gap-closing hand contradict the gap story -> v3 |
| v3 | (this) | not reviewed | link intrusions located at 100-116 deg PIP flexion (bars leave the pad envelope), design rule restated over the whole range; cylinder size; allowance vs load |
