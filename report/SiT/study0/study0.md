# Study 0: Contact mechanics and numerical representation in MuJoCo / MJWarp

정리: 2026-12-11. **정식 Study 0 — analytical foundation, existing evidence consolidated; implementation-specific diagnostics remain open.** [Formulation](formulation.md), [North Star](../../../paper-iros/north-star.md).

## 1. 질문

MuJoCo/MJWarp는 물체와 pad의 접촉을 어떤 방식으로 만들고 힘을 계산하는가? 어떤 접촉 조건에서 그 표현이 실제 물리와 달라지며, 그 차이를 물리적 contact morphology의 설계에 이용할 수 있는가?

Study 0의 목적은 새로운 solver를 만드는 것이 아니라, Study 1과 Study 2가 해결해야 할 문제를 구분하고 설계 가설을 도출하는 것이다.

## 2. Two separate stages: contact generation and force resolution

1. **Collision representation.** Physical surface를 primitive 또는 convex hull/분할 collider로 표현한다.
2. **Contact generation.** Candidate geom pair와 narrowphase에서 contact position, normal, distance를 생성하고 필요한 contact set을 선택한다. 실제 접촉 면적의 응력장을 직접 적분하는 것이 아니다.
3. **Constraint construction.** Contact frame, Jacobian, pair parameters, friction cone 및 condim에 따라 constraint rows를 만든다.
4. **Force resolution.** MuJoCo의 regularized constraint problem을 풀어 generalized contact force를 구한다.
5. **Integration.** 다음 state를 계산한다. 접촉점은 다음 collision update에서 달라질 수 있다.

이 두 단계의 실패를 구분한다. 정상적인 접촉점에서 너무 큰 overlap이 생기는 것은 force model의 문제일 수 있다. 반대로 contact가 없거나 잘못된 normal을 받으면 강성 보정만으로는 해결되지 않는다.

### 2.1 실제 CoDe pipeline

| 항목 | Training model |
|---|---|
| Environment | Isaac Lab / Newton 1.6.1 / MJWarp |
| Contact model | pad13_condim4_v1 |
| Friction | pad 1.3, object/other hand collider 0.5 |
| condim | pad/object 4 (normal, sliding, torsion) |
| Torsional friction | 0.003 m |
| Cone / impratio | elliptic / 1000 |
| solimp | (0.95, 0.99, 0.001, 0.5, 2) |
| solref | time constant 0.012 s, damping ratio 1 |
| Material assignment | same normal ke/kd and solimp on pad, object and other hand colliders; friction differs |

Source: [contact_model.py](../../../sim/isaaclab/src/code_isaaclab/contact_model.py). Values are authored defaults, subject to recorded overrides; distinguish the Newton builder ke/kd from the resolved MuJoCo contact coefficients.

**Important implementation distinction.** The earlier CPU MuJoCo probes, native MJWarp collision probes, and Newton 1.9 standalone experiments are not identical collision pipelines. In particular, [curvature.py](../../../sim/newton19/curvature.py) calls Newton CollisionPipeline and SolverMuJoCo with use_mujoco_contacts=False. It uses the MuJoCo solver but supplies Newton contacts, with its own ke/kd, impratio=10 and other settings. Do not attribute its contact counts to native MJWarp or silently assume they apply to the training hand.

The official MuJoCo documentation explains the [constraint formulation](https://mujoco.readthedocs.io/en/3.6.0/computation/), [solver parameters](https://mujoco.readthedocs.io/en/3.6.0/modeling.html#solver-parameters) and [MJWarp collision support](https://mujoco.readthedocs.io/en/3.6.0/mjwarp/). These are explanatory references, not proof of the exact installed package version or configuration. Record the actual version, collision provider, flags (including multiccd), geom types and contact limits in each new test.

## 3. Insight 1 — A soft constraint allows static penetration

The derivation in formulation.md gives the normal equilibrium depth for a single active contact:

$$
\delta=\frac{1-d}{d^2}d_w^2\tau^2\zeta^2\hat A F .
$$

At constant impedance, depth is proportional to load and approximately proportional to tau squared. Pad and rigid collider can exhibit similar relaxation under identical settings, even though only the former is meant to deform physically.

Because hat A approximates the inverse effective mass of the constraint, the same force produces a deeper equilibrium contact for a lighter object (delta ∝ F/m for an object much lighter than the hand). A physical pad's compression depends on the contact force and the pad, not on the mass of the object pressing it. This is a direct, testable nonphysical property of the representation: a stiffness calibrated with one object mass does not transfer to another. For this reason the isolated scenes apply loads as external forces to a fixed 30 g object rather than through object mass, and calibration and validation should use the object masses of the intended task. The mass dependence follows from the formula and from the phase1 lever list (A_hat as "the object's mass through A_hat"); a dedicated mass sweep has not been run.

Existing direct CPU/MJWarp probes match the single-contact prediction to approximately 0.001 mm in the reported test conditions. The prior walk audit's depth/prediction median was 1.00; 82% of contacts deeper than 1 mm lay within 0.5–2 times the predicted depth. This is evidence for relaxation, not proof every deep contact has that cause.

Newton 1.9 external-contact benchmark E3 independently found the 20 N tilted-cylinder depth 4.54 mm and backing overlap 0.54 mm unchanged over timestep 0.5×–2× and iteration limits 10–50. Increasing thickness to 6 mm removed backing overlap while leaving depth 4.90 mm. This is geometric tolerance, not improved fidelity.

**Implication for Study 1:** avoid loading rigid structures through a deliberately soft contact model where possible. Because pad and rigid colliders share the same normal response, Study 1's rigid impulse fraction measures exposure (which structure the object touches), not a material-dependent load share. **Implication for Study 2:** calibration and local geometry must make the remaining pad contacts physically meaningful over the operating loads.

## 4. Insight 2 — Less static penetration does not guarantee stability

Earlier training-model probes (phase1 §9):

| Condition | Static press 30 N | Approach peak | Other failure |
|---|---:|---:|---|
| Training settings | 1.44 mm | 2.86 mm | Traverse 3.9–4.7 mm |
| d=0.9999 | 0.014 mm | 2.57 mm | Flat cube traverse non-finite; hand probe 13–14/16 environments non-finite |
| tau=2 dt, d=0.9999 | 0.007 mm | 1.72 mm | Hand probe non-finite |
| tau <= dt, refsafe off | Non-finite | 11–38 m/s rebound reported | Large traverse overlap |

At high impedance, R becomes small; redundant contact rows can worsen conditioning. Short time constants can introduce unresolved stiff dynamics. These are plausible mechanisms; the observed divergence does not by itself identify singularity or prove that d approaching one removes damping. In fact the reference acceleration includes the damping coefficient. Do not claim that rigid contact is universally impossible in MuJoCo.

The CPU housing chatter probe uses 5 N sphere loading and housing impedance variations; its stored depth trace is supporting evidence, not a full GPU solver stability map.

**Design implication:** physically faithful AND numerically stable contact is the target. Test different rigid/pad calibration, actual timestep and solver settings before concluding a geometry change is necessary.

## 5. Insight 3 — Geometry and collision pipeline determine what the solver can see

Reported native MJWarp training-model probes (phase1 §§7–8):

| Contact configuration | Reported points per pair |
|---|---:|
| Sphere on flat or dome | 1 |
| Cylinder on flat or dome | 1 |
| Cube face on flat | 4 |
| Cube edge on flat | 2 |
| Cube vertex / pyramid apex on flat | 1 |
| Pyramid face on flat | 3 |
| Tested objects on dome | 1 |

CPU MuJoCo produced 4–5 contacts for the tested cylinder/flat combination; native MJWarp produced one, even with the multiccd toggle in those probes. At 30 N, the reported flat cube-face depth was 0.68 mm versus 1.44 mm for a one-point case.

Newton 1.9 external collision experiments (Track A5) have a different observed pattern: a flat pad produced sphere/cylinder/block contact counts 1/2/4 in the reported calibrated comparison, whereas the dome often produced one contact for all. Flat had good held-out model agreement after a single sphere-load calibration. This is evidence for an implementation-dependent relation between geometry and sparse representation, not a universal 1/2/4 rule or physical ground truth.

**Study 2 hypothesis:** a useful physical pad preserves relevant object-dependent force–deformation and wrench differences with few, reliably generated contact points. A dome may collapse different contact situations into a similar point representation, but this must be checked in the actual training pipeline and against physical measurements.

## 6. Insight 4 — Contact multiplicity changes the numerical mechanics

For the same exterior flat surface, Newton 1.9 point-contact C2/C2b tests changed only collider decomposition on a fixed body.

- Block at 20 N: indentation 1.23 mm with one collider, 0.65 mm with eight.
- Sphere at 20 N: 4.54 mm versus 1.93 mm (one versus eight). With one collider the sphere passes the 4 mm pad and one of its two contacts is on the backing, so this pair mixes decomposition with backing contact; the block is the cleaner example.
- Block traverse at 5 N: height variation 0.02 mm versus 1.85 mm (one versus four), drive force standard deviation 0 versus 2.08 N. With four colliders the block tipped (up to 89°), so the 1.85 mm includes tipping rather than height change over a seam alone; the seam made the block catch and tip.
- Cylinder rolling at 5 N: peak drive force 0.03 N versus 0.94 N (one versus eight).

These are not changes in the physical external envelope. Extra constraints and internal convex corners can change stiffness, normals and motion. Parallel springs are an intuition, not an exact coupled constraint law. Hydroelastic was relatively insensitive in static decomposition tests but failed in some dynamic cases; it is a comparison model rather than a truth reference.

Texture can increase contact count and reduce overlap at default stiffness, but smooth-pad calibration can match the smooth hydroelastic reference as well or better in the reported normal indentation tests. Some textures improve sphere twist resistance in a test without explicit torsional friction, not all wrench conditions. The full-hand sine-wave V1W produced buffer overflows at default capacity; this demonstrates a cost/reliability trade-off, not a general superiority or inferiority of texture.

**Study 2 hypothesis:** optimize useful contact information per computational budget rather than maximize contact count. Investigate contact normals, locations, manifold changes and wrench; distinguish genuine physical topography from arbitrary decomposition.

## 7. Insight 5 — Dynamic contact errors are different from equilibrium relaxation

Earlier native MJWarp probes at 0.3 m/s recorded peak depth 2.6 mm against 0.74 mm static. The observed scaling with v*tau is an empirical approximation for this approach setup, not a collision-detection delay: constraints act when active. At traverse, a one-step loss under 6 N and object mass 30 g gave 3.3–3.9 mm overlap, comparable to the simple semi-implicit free-acceleration estimate F/m * dt^2 = 3.47 mm at 1/240 s. This estimate is conditional on the initial velocity and force history.

A real contact can legitimately open or switch. Distinguish unintended contact loss and spurious normal/force changes from physical transitions. Older low-force crease pinches exhibited overlap beyond the single-contact prediction; the mechanism remained open. Newer A6 high-load static intrusion demonstrates that not all through-pad failures are crease pinches. Actual RL edge configurations still require a controlled reproduction.

**Study 1 insight:** control where the object meets the hand and whether a rigid direct hit is possible. **Study 2 insight:** stable contact generation and force resolution must survive realistic changes in object pose, moving seams and load, not only static presses.

## 7b. Spatial representation of a distributed contact (analytical foundation for morphology design)

A foundation for designing pads, not a contribution: each result follows from the static equilibrium of a unilateral
elastic foundation and of independent normal contacts. Derivations, code and verification are supplementary
([experimental/study0_analysis.md](../experimental/study0_analysis.md); `design/core/contact_mechanics`, tests
`design/tests/test_contact_mechanics.py`). Three messages carry into the design:

1. **Normal compliance is not enough.** Calibrating contact stiffness fixes the normal force–depth response; it does
   not fix the moments. A single contact at the centre of a face has no rotational stiffness at any calibration.
2. **Where the contacts are decides which wrench can be represented.** At fixed preload, rotational stiffness is the
   stiffness-weighted spatial covariance of the contact locations; the centre of pressure, and the moments the set can
   carry, are bounded by the contacts' convex hull. Capability (what unilateral contact and friction admit) and
   response (what the compliance law generates) are different quantities.
3. **A representation exact at the nominal configuration fails when the contact region changes.** Two contacts at the
   2-point Gauss positions reproduce a face's normal and rotational stiffness in full contact, but a 16 mm face on a
   1e9 Pa/m foundation lifts off at 0.06 deg (2 N) to 0.14 deg (5 N); beyond that the active region shrinks and only a
   distribution covering the potentially active area keeps the centre of pressure right (error falling about as
   N^-2 with uniform coverage).

| Analytical result | Role in the design |
|---|---|
| Continuous Winkler foundation | Analytical reference for distributed contact |
| Continuous-to-discrete approximation | Representation limit of point contact |
| Spatial covariance and rotational stiffness | Basis for placing contact points |
| Gauss-point approximation | Accuracy at the nominal configuration |
| Partial contact and lift-off | Why a changing contact region matters |
| Centre-of-pressure convergence | Why a spatial contact distribution is needed |
| Wrench capability formulation | Range of forces and moments a contact set admits |

What Study 0 tells the designer is *what* a pad must give the solver; Study 2 tests *which* physical surfaces give it,
through the actual collision detector and solver.

## 8. From mechanics to morphology

| Mechanism | Study 1: where contact occurs | Study 2: how contact is represented |
|---|---|---|
| Soft rigid contact | Continuous coverage reduces rigid exposure and mixed support | Calibrated pad/rigid material response |
| Finite relaxation | Shield rigid load paths | Physically justified force-depth response, local thickness |
| Sparse points & shape dependence | Preserve usable contact surface across articulation | Geometry with transferable calibration and useful wrench representation |
| Artificial seam / dropout | Avoid unnecessary physical boundaries | Stable collision representation, dynamic transition tests |
| Cost and conditioning | Coverage without additional large constraint cost | Sparse robust contacts, not dense collider proliferation |

Study 1 is formal and its core simulated load-path evidence is consolidated. Study 2 remains exploratory; the mechanisms above are hypotheses to test against meaningful shape and manipulation requirements.

## 9. Numerical stability measurands

Numerical stability is reported as separate failure modes, not one score. Study 0 defines what is measured; whether an observed event is a numerical artifact is decided in Study 2 from controlled experiments with a known physical response. A change in contact count is not instability by itself, and a force spike is not nonphysical by itself: real impacts and contact transitions produce both.

| Measurand | How it is measured | Unit |
|---|---|---|
| Force fluctuation | Standard deviation of the contact force in a constant-load, steady-state window | N, % of the mean |
| Contact chatter | Repeated contact on/off switching where contact should persist | events/s |
| Contact count variation | Change in active contact count between consecutive physics steps | changes/s |
| Unintended contact loss | Loss of a contact that should persist: count and duration | events/s, % of time |
| Force spike | Contact force outside the physically expected range | events/s, N |
| Velocity spike | Body velocity outside the physically expected range | events/s, m/s |
| Divergence | Episodes with non-finite states or numerical blow-up | % of episodes |

All are recorded at the physics substep, not the policy control rate, so that short chatter and spikes are not missed. "Should persist" and "expected range" are defined per controlled experiment in Study 2; no thresholds are set here.

## 10. Closure tests (not yet established)

- Reproduce a compact matrix of sphere/cylinder/block × flat/dome/crown using the actual native training collision provider and Newton external provider. Record collision flags, geom IDs, contact position/normal/depth, active rows, force, object pose and buffer state.
- Check the equilibrium formula under distinct pad/rigid parameters, load and effective mass (a mass sweep at fixed external force: the predicted delta ∝ F/m); separate generation failures from conditional calibration residuals.
- Validate multi-contact interpretation by changing normals, locations and count separately; compare resultant wrench and solver coupling, not just contact count.
- Map transient stability under step load, approach, orientation changes, moving seams and opposing contact. Include timestep/iteration sensitivity, lost contacts and non-finite episodes, not only successful trajectories.
- Use measured pad response (coupon or validated FEM) to distinguish physical compliance and damping from numerical artifacts. Keep high-fidelity models as diagnostic references and report computation at the tested configurations.

These are focused Study 0 closure tests or shared diagnostic protocols, not a request to repeat all Study 2 morphology sweeps. Study 2 owns pad design comparison and redesign; the later RL study owns failure discovery and policy validation.

## 11. Source records

Evidence snapshot: `4d30d86ab08ade5d5383a60cb365f001fdeac0cc`. No experiments were rerun for this consolidation.

- [Original contact-level evidence](../../../docs/experimental/stay_in_touch/phase1_contact_benchmark.md), especially §§7–9, 16–17.
- [Manuscript SSoT](../../../paper-iros/SSoT.md), §2 (historical interpretation; qualify superseded generalizations using this report).
- [Track A](../experimental/geometry.md), [Track C](../experimental/collision_representation.md), [Track B](../experimental/texture.md), [Track E](../experimental/numerical_benchmark.md).
- [mech_chatter.json](../data/mech_chatter.json), [mech_pad_curves.json](../data/mech_pad_curves.json), [newton19_sensitivity.json](../data/newton19_sensitivity.json), [newton19_decomposition.json](../data/newton19_decomposition.json), [newton19_dynamic_seams.json](../data/newton19_dynamic_seams.json).
- [Formal Study 1](../study1/study1.md).

## Interpretations moved from the experimental records (2026-12-11)

Verbatim from the track reports, where these readings first appeared; the raw tables stay in [experimental/](../experimental/). They are earlier readings, kept for traceability; where this study's main text differs, the main text holds.

### E3 — 읽기 (from `experimental/numerical_benchmark.md`)

- 반복 수(10–50)는 어떤 조건도 바꾸지 않았다. 풀이가 10회 안에 수렴한다.
- 정지 깊이(구 4.54 mm, A6의 pad 관통과 뒤판 접촉, 6 mm pad의 뒤판 접촉 없음)는 시간 간격과 관계없다. 점 접촉의
  깊이는 강성과 하중이 정하는 평형값이다.
- 이음매 효과는 시간 간격에 일부 좌우된다. substep을 절반으로 줄이면 이음매 위 원통을 잃지 않고(대신 4 mm pad보다
  깊은 5.11 mm), 가로지르기의 깊이 변동이 0.54에서 0.11 mm로 줄어든다. 이음매 옆 구는 모든 설정에서 잃는다.
- hydroelastic은 substep 절반에서 깊이가 0.80에서 0.68 mm로 바뀌고, 2배에서는 상자 8개 장면이 물체를 잃는다.
  hydroelastic의 분할 불변성(상자 하나 대 8개)은 기준과 절반 substep에서는 유지된다.
- 따라서 Track A의 관통 결론과 두께 결론은 수치 설정과 관계없고, Track C의 이음매 효과 크기는 시간 간격에 따라
  달라진다(있고 없음은 그대로).

