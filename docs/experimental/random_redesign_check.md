# Random redesign check: does E follow Delta_contact in an unbiased sample?

Playground (experimental). Reviewers object that the Drake dose-response evidence (the 18-hand correlation set in
`sim/drake/analyze.py` `DESIGN`, built by `design/scripts/study/exploratory/e18_rct_dose.py` with Delta_contact held at
chosen levels and Delta_skel pushed down or up) could be manufactured by how the set was built: range restriction or
selection. This check draws CFL redesigns for the 7 mm interface at random from the same redesign problem, measures
Delta_contact and Delta_skel only after drawing, and runs the same Drake measurements on them.

## 1. Pre-registration (written 2026-11-28, before sampling and before any simulation)

### Redesign problem (same as the correlation set's 3 -> 7 mm hands)

- O = Study 1's CFL for the 3 mm pad at q_req = 120 deg (`cfl_q120_h3to7_h0`), L_f = 90 mm.
- Search space and constraints = e18's: the linkage mechanism's 12 search coordinates and box under the 7 mm Study 1
  goal config (`one_finger.yaml`, `study1_designs("cfl", ..., 120)[7.0].config`): L_f in [89.95, 90.05] mm, closure,
  pin spacing, pivot pins, MCP/PIP servo packaging, pad collision over [0, 120 deg], reach of 120 deg,
  transmission angle in [30, 150] deg, and the mechanism's other feasibility checks (`base.evaluate(x).feasible`).
  b_z = a_z = 0 (fixed by the box, as for every correlation-set hand).

### Sampling scheme

- A Latin hypercube over the search box was tried first: 0 of 8000 draws were feasible (most fail reach, transmission
  angle and pad collision together). Rejection sampling from the box is therefore not usable.
- Instead: a hit-and-run slice sampler (`design/scripts/study/exploratory/e26_random_redesign.py sample`). From a
  feasible point it draws a direction uniform on the sphere in box-normalised coordinates, a point uniform on the box
  chord along it, and shrinks toward the current point (Neal 2003) until a point is accepted. Its stationary
  distribution is uniform over the accepted set in the search coordinates, i.e. the same measure as a Latin hypercube
  over the box, restricted to the accepted set.
- n = 24 independent chains, each started from a known feasible 7 mm design picked at random (seed 1) from Study 1's
  7 mm coverage fronts (`output/study/linkage/cfl_q120_h7{,_cont}/run_*/pareto.csv`) and Study 2's 7 mm CFL front.
  None of the starts is a correlation-set hand or was targeted at a Delta value. Each chain runs 1500 steps; its last
  state is its draw (one draw per chain).
- Coverage floor: accepted = feasible and C_pad >= 0.60. Why: a redesign is meant to be a usable hand for the thicker
  pad; the correlation set's hands sit at C_pad 0.67-0.73 (e18 used a floor of 0.70). 0.60 is deliberately below that
  range so the sample is not restricted to the near-optimal band, while excluding hands whose pads cover so little of
  the finger that O's placements fall off them. The floor is fixed here, before any Delta was measured.
- Delta_contact (paper Delta^prox_distal) and Delta_skel (fingertip path in the finger-base frame), both in mm, are
  computed afterwards (`measure`, Study 2's `_row`, as in e18). The sampler never computes them.
- Hands: `hands` writes `design/output/sim/study3/hands/cfl_q120_h3to7_rnd1_<NN>.yaml` by Study 3's mapping
  (`make_hands.hand_parameters`, checked to 1e-6 mm). Drake names them `rnd1_<NN>`.

### Measurements (no change to any existing setting)

- Experiment 21 (power-grasp hold / pull-out) and experiment 23 (grasp acquisition) in `sim/drake/two_pad_drake.py`,
  O's impedance setpoint reused (condition A, `--setpoint shared`), same placements (Study 3 grasps), mu 1.3 and 2.0,
  rho 15 and 20 mm; e21 with `run_batch.sh`'s arguments, e23 with `run_pullin.sh`'s (offsets 3 and 6 mm). Point
  contact under tags `e21` / `e23`; hydroelastic (if time allows) under `e21` / `e23h` with `run_hydro.sh`'s rule.
  The new hands carry new names, so O's existing logs are the pairing partner and nothing existing is overwritten.
- E per hand exactly as the existing pipeline: `paper-rss/figures/fig4_sync.py` `pull_pairs` / `acquire_pairs`
  (= `analyze.error` / `analyze_roll.error`), E = median over kept pairs of |D(H)/D(O) - 1|.
- A hand enters a task's analysis if its E is defined (at least one kept pair), as in the existing pipeline. Hands
  with E undefined are listed. Sensitivity: the same tests on hands with >= 10 kept pairs.

### Prediction (primary: point contact, each of the two tasks separately)

1. Spearman rho(E, Delta_contact) > 0 with one-sided permutation p < 0.05 (20000 permutations).
2. Spearman rho(E, Delta_skel) not significant (two-sided permutation p >= 0.05).
3. Partial Spearman rho(E, Delta_contact | Delta_skel) > 0 (rank-based partial correlation).

Also reported (not part of the pass/fail): partial rho(E, Delta_skel | Delta_contact), 95% percentile bootstrap CIs
(10000 resamples of hands) for all four coefficients, the sample's ranges of Delta_contact and Delta_skel and their
Spearman correlation, and the same tests under hydroelastic contact.

### What would refute it

- For a task, if 1 fails (rho with Delta_contact not positive at p < 0.05), the claim is not supported on an unbiased
  sample for that task.
- If 2 fails (E correlates significantly with Delta_skel), the "not Delta_skel" half of the claim is not supported;
  if in addition the partial rho with Delta_skel given Delta_contact has a bootstrap CI excluding 0 while the partial
  rho with Delta_contact given Delta_skel does not, the sample points to Delta_skel rather than Delta_contact.
- If 3 fails (partial rho <= 0), the Delta_contact association is explained by Delta_skel in this sample.
- The prediction holds overall only if 1-3 hold for both tasks under point contact.

## 2. What was run (2026-11-28)

- Sampling: `e26_random_redesign.py sample` (24 chains x 1500 steps, 163,772 evaluations, 100 min on 8 niced
  workers). 33 known feasible starts with C_pad >= 0.60 remained after excluding 3 that are existing Study 3 hands.
  Chains moved 0.39-1.16 (box-normalised Euclidean distance) from their starts, and 0.19-1.03 over their second
  half. Outputs: `design/output/study/exploratory/e26_random_redesign/{chains_rnd1.json, designs_rnd1.csv,
  sample_rnd1.log, hands_rnd1.log}`.
- `measure`, then `hands`. **Deviation 1:** 2 of the 24 draws (rnd1_07: Delta_contact 3.07, Delta_skel 4.35 mm;
  rnd1_18: 4.41, 6.82 mm) are feasible in the study's linkage model but cannot be represented by the CoDe hand model
  (`B must lie past A along the finger`), so no hand file was written and they were not simulated. n = 22 per test.
- Drake point contact: `sim/drake/run_rnd1.sh point` (e21 via `run_batch.sh`, e23 via `run_pullin.sh`), logs
  `sim/drake/logs/dk_rnd1_*_point-e21_*.json`, `dkpullin_rnd1_*_point-e23-a*_*.json`.
- Drake hydroelastic: experiment 23 only (`run_rnd1.sh hydro23`, tag `e23h`). **Deviation 2:** experiment 21 under
  hydroelastic contact was started and stopped after 3 of 88 files. It takes about 280 s per file here (about 7 h for
  all of them). The first hand (rnd1_00) showed why: at O's placements its pads press the cylinder about 10x harder
  than O's do (pre-release pad normal force 53 N vs O's 1.8 N at q0 = 90 deg, mu 1.3, rho 15). Gate 0 passed
  0/64 and 0/68 at mu 1.3 (O: 36/64, 32/68) because the cylinder was ejected. The 3 partial files were deleted;
  `run_rnd1.sh hydro21` runs it if wanted.
- Analysis: `sim/drake/analyze_rnd1.py` -> `report/KiT/experimental/random_redesign_rnd1.json`. E comes from
  `fig4_sync.pull_pairs` / `acquire_pairs`; the script asserts that these reproduce R's published point E for both
  tasks. Partial-correlation p values (not in the pre-registration, reported for information) use Freedman-Lane
  residual permutation, two-sided.

## 3. Results

### The sample

| | sampled (24) | simulated (22) | correlation set (18, analyze.DESIGN) |
|---|---|---|---|
| Delta_contact (mm) | 3.07-10.36 | 4.33-10.36 | 0.35-5.40 |
| Delta_skel (mm) | 1.63-7.74 | 1.63-7.74 | 0.38-12.72 |
| Spearman(Delta_contact, Delta_skel) | +0.07 | +0.18 | |
| C_pad | 0.600-0.674 | 0.600-0.674 | 0.67-0.73 |

Drawn uniformly, a feasible 7 mm redesign almost always changes the contact path a lot. None of the 24 draws comes
below 3 mm, and all 22 simulated draws are above 4.3 mm. The correlation set lies mostly below that (15 of 18 hands
under 4 mm). The two samples therefore cover largely different parts of the Delta_contact axis. In this sample
Delta_contact and Delta_skel are close to independent (rho +0.07 / +0.18). C_pad crowds toward the floor, as
expected: most of the feasible volume lies at lower coverage.

### Pre-registered tests (n = 22, all hands have >= 13 kept pairs under point contact)

| task, contact | rho(E, Dc) [95% CI] | p (1-sided) | rho(E, Ds) [95% CI] | p (2-sided) | partial Dc given Ds [CI] | partial Ds given Dc [CI] |
|---|---|---|---|---|---|---|
| pull-out e21, point | +0.17 [-0.30, +0.59] | 0.22 | -0.41 [-0.72, +0.10] | 0.059 | +0.28 [-0.25, +0.70] (p 0.22) | -0.46 [-0.77, +0.04] (p 0.038) |
| acquisition e23, point | +0.25 [-0.21, +0.64] | 0.13 | -0.40 [-0.71, +0.12] | 0.070 | +0.36 [-0.14, +0.71] (p 0.11) | -0.46 [-0.74, +0.02] (p 0.036) |
| acquisition e23, hydro | +0.22 [-0.25, +0.62] | 0.16 | -0.33 [-0.67, +0.20] | 0.14 | +0.31 [-0.21, +0.72] (p 0.18) | -0.39 [-0.74, +0.11] (p 0.082) |
| pull-out e21, hydro | not run (Deviation 2) | | | | | |

E ranges: pull point 0.16-1.63 (37-48 pairs per hand), acquisition point 0.17-2.41 (13-25 pairs), acquisition hydro
0.23-2.81 (3-13 pairs). Sensitivity (>= 10 pairs) is the same as the primary analysis under point contact. Under
hydro (n = 18) it gives rho_c +0.26 (p 0.15), rho_s -0.43 (p 0.073), partials +0.34 / -0.48.

Per-hand E (point):

| hand | Dc | Ds | C_pad | E pull | E acquire |
|---|---|---|---|---|---|
| rnd1_15 | 4.33 | 2.73 | 0.618 | 0.67 | 0.58 |
| rnd1_06 | 4.66 | 3.76 | 0.674 | 0.39 | 0.67 |
| rnd1_01 | 5.10 | 4.82 | 0.609 | 0.73 | 0.97 |
| rnd1_00 | 5.94 | 3.40 | 0.617 | 1.18 | 1.28 |
| rnd1_02 | 6.02 | 1.69 | 0.623 | 0.93 | 1.14 |
| rnd1_17 | 6.27 | 3.68 | 0.624 | 0.69 | 1.23 |
| rnd1_19 | 6.37 | 7.74 | 0.609 | 0.31 | 0.45 |
| rnd1_22 | 6.57 | 2.99 | 0.634 | 0.68 | 0.55 |
| rnd1_23 | 6.67 | 4.82 | 0.616 | 0.16 | 0.17 |
| rnd1_12 | 6.75 | 3.26 | 0.608 | 1.00 | 1.03 |
| rnd1_21 | 6.83 | 6.89 | 0.604 | 0.22 | 0.27 |
| rnd1_09 | 6.99 | 1.63 | 0.608 | 0.48 | 0.66 |
| rnd1_10 | 7.02 | 4.57 | 0.640 | 1.20 | 1.54 |
| rnd1_20 | 7.08 | 5.41 | 0.603 | 0.40 | 0.55 |
| rnd1_05 | 7.09 | 4.05 | 0.619 | 1.00 | 1.41 |
| rnd1_14 | 7.13 | 3.83 | 0.621 | 1.07 | 1.67 |
| rnd1_13 | 7.14 | 4.58 | 0.609 | 0.50 | 0.79 |
| rnd1_03 | 7.43 | 6.52 | 0.610 | 0.23 | 0.17 |
| rnd1_08 | 9.11 | 4.55 | 0.604 | 0.53 | 0.62 |
| rnd1_04 | 9.22 | 2.60 | 0.600 | 0.67 | 1.02 |
| rnd1_11 | 10.35 | 3.74 | 0.613 | 1.53 | 2.17 |
| rnd1_16 | 10.36 | 4.40 | 0.604 | 1.63 | 2.41 |

### Verdict against the pre-registration

**The prediction did not hold.** Prediction 1 (rho with Delta_contact positive at p < 0.05) fails for both tasks
under point contact: rho = +0.17 (p 0.22) and +0.25 (p 0.13), with CIs spanning 0. Prediction 2 (rho with Delta_skel
not significant) holds formally (p 0.059, 0.070), but only just. The sign is negative, and the partial
correlation with Delta_skel given Delta_contact is the strongest coefficient in the table (-0.46, permutation
p ~0.04, bootstrap CIs just reaching 0). Prediction 3 (partial with Delta_contact given Delta_skel > 0) holds only as
a point estimate (+0.28, +0.36; CIs span 0). Hydroelastic acquisition shows the same pattern.

By the refutation rules of Section 1: the claim is not supported on this unbiased sample for either task, because 1
fails. The sample does not point to Delta_skel as the positive driver instead. The Delta_skel association is negative
(larger fingertip-path change, smaller E), and its partial CI does not exclude 0.

### Reading (not pre-registered)

- Range: the random sample and the correlation set cover different parts of the Delta_contact axis. Below about
  4 mm, the region the correlation set fills and where the paper's hands (CoDe, R) sit, this sample has no data, so
  it can neither confirm nor refute the dose-response there. What it shows is that over the range a uniform draw
  produces (4.3-10.4 mm), E does not rise with Delta_contact in a detectable way at n = 22. Across those hands E
  varies by a factor of 10 (0.16-1.63), and Delta_contact does not explain it.
- Exploratory pooling (`sim/drake/analyze_rnd1_pooled.py` ->
  `report/KiT/experimental/random_redesign_rnd1_pooled.json`): the correlation set alone gives rho_c +0.67 (pull, n 16)
  and +0.87 (acquire, n 18). Pooling it with the 22 random hands gives rho_c +0.48 (p 0.0015) and +0.56 (p 0.0002),
  partial Dc given Ds +0.42 [+0.03, +0.71] and +0.52 [+0.17, +0.79]. Most of the pooled association comes from the
  correlation set's low-Delta_contact hands, which have low E. These pooled numbers are not a substitute for the
  pre-registered test, and they reuse the constructed set that the reviewers object to.
- The hands with the lowest E in the sample (rnd1_23, _21, _03, _19: E 0.16-0.31) all have large Delta_skel
  (4.8-7.7 mm) at mid-range Delta_contact. Those with the highest E (rnd1_16, _11, _10, _00) have large Delta_contact
  and moderate Delta_skel. Whatever separates them, it is not captured by Delta_contact as a single max-deviation
  number. A defensible paper statement would restrict the dose-response to small Delta_contact (the near-O redesigns)
  or test another descriptor. That needs a new pre-registered sample that also covers Delta_contact < 4 mm. Uniform
  sampling cannot provide one, because that region holds very little of the feasible volume.

## 4. rnd2 pre-registration: low-range sample, Delta_contact < 4 mm (written 2026-11-28, before sampling and simulation)

rnd1 found no draws below 4.3 mm (simulated), which is where R, CoDe and 15 of the 18 correlation-set hands sit.
rnd2 asks whether E follows Delta_contact inside that range, again without constructing the sample.

### Sampling

- Same redesign problem, search coordinates, box, constraints and C_pad >= 0.60 floor as rnd1 (Section 1).
- Accepted set additionally requires Delta_contact < 4 mm (Study 2's definition, as in `measure`). The slice
  sampler enforces it as an acceptance constraint (`e26_random_redesign.py sample --tag rnd2 --dc_max 4`): a proposed
  point counts as inside only if it is feasible, has C_pad >= 0.60 and has Delta_contact < 4 mm. This keeps the
  stationary distribution uniform over the restricted set. Delta_contact is used only as a yes/no membership test,
  never as a target or objective. Delta_skel is never computed during sampling.
- n = 24 chains x 1500 steps, seed 1; each chain's last state is its draw.
- Starts: the same sources as rnd1 (Study 1's 7 mm coverage fronts `cfl_q120_h7{,_cont}/run_*/pareto.csv` and
  Study 2's 7 mm CFL front) filtered to the accepted set. Existing Study 3 hands are excluded (3 removed). That leaves
  21 starts: 16 from Study 1 fronts, 5 from the Study 2 front. Their Delta_contact values are 0.84-1.88 mm (17) and
  3.91 mm (4). 24 starts are drawn from the 21 at random with replacement, each chain with its own random stream.
  A throwaway timing run (8 chains x 10 steps) was made and deleted before this was written.
- Hand export, as rnd1: draws the CoDe hand model cannot represent are not simulated, and are listed.

### Measurements and analysis

Exactly as rnd1. Drake e21 and e23 under point contact with the same scripts and arguments. Hands are named
`rnd2_<NN>`; logs use tags e21 / e23 so that O's logs are the pairing partner. Hydro e23 (`e23h`) if time allows,
hydro e21 not run. E comes from `fig4_sync` pair functions. Tests: `analyze_rnd1.py` run on the rnd2 designs.

### Predictions (point contact, each task)

1. Spearman rho(E, Delta_contact) > 0, one-sided permutation p < 0.05.
2. rho(E, Delta_skel) not significant (two-sided p >= 0.05).
3. Partial rho(E, Delta_contact | Delta_skel) > 0.

Refutation, as Section 1: if 1 fails, the dose-response is not supported inside the low range for that task. If 2
fails and the partial with Delta_skel given Delta_contact has a CI excluding 0 while the partial with Delta_contact
does not, the sample points to Delta_skel. If 3 fails, Delta_skel explains the Delta_contact association. The
prediction holds only if 1-3 hold for both tasks.

### Pre-registered pooled analysis: rnd1 + rnd2

All simulated rnd1 and rnd2 hands together (point contact, each task) are tested with the same three predictions and
the same refutation rules. Together the two samples span the feasible range without the constructed set. Note that
the pooled sample is not uniform over the whole feasible set: the low range is oversampled relative to its volume.
It is a stratified sample of two strata (Delta_contact < 4 mm and unrestricted).

## 5. rnd2 results (2026-11-29)

Run: sampler 24 x 1500 steps, 168,631 evaluations, 101 min. Chains moved 0.30-0.68 from their starts and 0.23-0.61
over their second half, less than rnd1 because the restricted set is smaller. All 24 draws were representable by the
CoDe hand model, so n = 24 with no exclusions. Drake e21/e23 point and e23 hydro: `TAG=rnd2 sim/drake/run_rnd1.sh
point|hydro23`. Outputs: `design/output/study/exploratory/e26_random_redesign/*_rnd2.*`, hands
`cfl_q120_h3to7_rnd2_<NN>.yaml`, logs `sim/drake/logs/*rnd2_*`, analysis
`report/KiT/experimental/random_redesign_rnd2.json` and, pooled, `random_redesign_rnd1_rnd2.json`
(`analyze_rnd1.py --tags rnd2` / `--tags rnd1 rnd2`).

### Samples

| | rnd2 (24) | rnd1 + rnd2 (46 simulated) |
|---|---|---|
| Delta_contact (mm) | 1.92-3.99 | 1.92-10.36 |
| Delta_skel (mm) | 3.68-12.35 | 1.63-12.35 |
| Spearman(Dc, Ds) | +0.06 | -0.49 |
| C_pad | 0.604-0.685 | 0.600-0.685 |

Inside the restricted set the draws again bunch toward its edge (20 of 24 above 3 mm), and Delta_skel is larger than
in rnd1. In the pool, Dc and Ds are therefore anti-correlated (-0.49) because of the two strata. This is a design
feature of the stratification, not a property of the feasible set.

### Tests

| sample, task, contact | n | rho(E,Dc) [CI] | p 1-s | rho(E,Ds) [CI] | p 2-s | partial Dc given Ds [CI] | partial Ds given Dc [CI] |
|---|---|---|---|---|---|---|---|
| rnd2, pull-out, point | 24 | +0.08 [-0.42,+0.51] | 0.36 | -0.43 [-0.73,-0.04] | 0.039 | +0.12 [-0.39,+0.54] | -0.44 [-0.73,-0.04] |
| rnd2, acquisition, point | 24 | +0.10 [-0.38,+0.52] | 0.32 | -0.21 [-0.62,+0.21] | 0.33 | +0.11 [-0.36,+0.54] | -0.21 [-0.64,+0.23] |
| rnd2, acquisition, hydro | 24 | +0.21 [-0.27,+0.59] | 0.16 | -0.17 [-0.58,+0.24] | 0.41 | +0.22 [-0.25,+0.62] | -0.19 [-0.63,+0.26] |
| pooled, pull-out, point | 46 | +0.36 [+0.07,+0.61] | 0.007 | -0.61 [-0.74,-0.42] | <0.001 | +0.10 [-0.19,+0.41] | -0.53 [-0.69,-0.29] |
| pooled, acquisition, point | 46 | +0.45 [+0.18,+0.67] | 0.001 | -0.57 [-0.74,-0.35] | <0.001 | +0.24 [-0.01,+0.52] | -0.45 [-0.67,-0.16] |
| pooled, acquisition, hydro | 46 | +0.44 [+0.15,+0.66] | 0.002 | -0.51 [-0.70,-0.27] | <0.001 | +0.25 [-0.02,+0.51] | -0.38 [-0.62,-0.08] |

E ranges for rnd2: pull 0.16-0.94 (13-52 pairs), acquisition point 0.10-1.21 (22-25 pairs), acquisition hydro
0.09-1.69 (8-13 pairs). Sensitivity with >= 10 pairs: identical under point contact (one pull hand has 13 pairs).
Under hydro, rnd2 n = 23 gives rho_c +0.21, rho_s -0.17. The pooled hydro n = 41 gives rho_c +0.37 (p 0.01) and
rho_s -0.48 (p < 0.001), partials +0.20 / -0.37.

### Verdict against the pre-registration

**rnd2: the prediction did not hold.** Inside Delta_contact < 4 mm, E does not follow Delta_contact for either task:
rho +0.08 and +0.10 (p 0.36, 0.32), and the partials are near zero. For pull-out, prediction 2 also fails: E
correlates negatively with Delta_skel (-0.43, CI excluding 0).

**Pooled rnd1 + rnd2: the prediction did not hold.** Prediction 1 holds (rho_c +0.36, p 0.007; +0.45, p 0.001).
Prediction 2 fails for both tasks, and the Delta_skel association is stronger than the Delta_contact one: -0.61 and
-0.57. Prediction 3 is positive only as a point estimate (+0.10, +0.24), with CIs including 0. The partial with
Delta_skel given Delta_contact has CIs excluding 0 (-0.53, -0.45) while the partial with Delta_contact does not. By the
pre-registered rule, the pooled sample points to Delta_skel rather than Delta_contact, with a negative sign: larger
fingertip-path change, smaller E. Because the strata make Dc and Ds anti-correlated (-0.49), the pooled marginal
rho_c is largely carried by Ds. Hydro acquisition gives the same pattern.

### Reading (not pre-registered)

Across both unbiased samples, Delta_contact as a single max-deviation number does not order E. That holds inside the
low range (rnd2), inside the high range (rnd1), and once Delta_skel is controlled in the pool. The constructed set's
strong rho (+0.67 / +0.87) does not replicate on random redesigns of the same problem. The negative Delta_skel
association is consistent across rnd1, rnd2 and the pool, but it is not a claim the paper makes, and no mechanism for
it has been tested here.
