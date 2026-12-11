# Stay in Touch — North Star

Revised 2026-12-11. This file defines the research direction, not the current manuscript's established claims. The manuscript snapshot (Stay-in-Touch-IROS2027, commit 7a20668) and [SSoT.md](SSoT.md) remain unchanged. Follow [writing-rules.md](writing-rules.md). Experimental evidence and unresolved hypotheses live in the existing report/SiT/ and docs/experimental/stay_in_touch/ records.

## In one sentence

Design contact interfaces that remain physically faithful and numerically stable under computationally inexpensive contact models, even under aggressive exploration by learned policies, while preserving useful manipulation in the real hand.

The practical goal is to make physically invalid contact and numerical contact instability difficult to induce without relying on specialized reward engineering or a more expensive contact model.

The mechanism inside a finger may be complex; the object does not have to experience that complexity.

## The problem

A learned policy can succeed in simulation through contacts that a physical hand cannot produce. Better contact models, calibration, numerical settings and learning safeguards can help. But the physical geometry is also a design choice, not merely an input to the simulator.

Large-scale learning creates a practical incentive to use inexpensive contact models. The question is not whether point contact is universally sufficient, but which physical contact interfaces can be represented faithfully enough by a fixed, inexpensive model.

Keep in Touch provides the freedom to redesign the contact interface. Stay in Touch asks how to use that freedom.

## The research question

Can we redesign a physically realizable contact interface so that useful manipulation learned with point contact remains physically admissible and numerically stable, without requiring a more expensive contact model, specialized reward engineering or sacrificing mechanical capability?

The original continuous-interface hypothesis remains important, but is one candidate solution, not the thesis. Rigid shielding, pad shape, local thickness, material distribution, and the collision representation that a physical surface admits are design variables.

## The argument

| Step | Claim or question |
|---|---|
| Observation | Task success does not establish physical admissibility; learned policies reveal contact configurations that scripted tests can miss. |
| Diagnosis | Separate physical exposure to fragile contacts, contact generation errors, inaccurate force/deformation responses, and numerical instability. |
| Design | Change the physical interface to reduce those errors under a fixed inexpensive model. |
| Realization | Use contact-centric articulation where it makes the desired interface mechanically feasible. |
| Validation | Demonstrate improved contact fidelity, fewer invalid learned contacts and fewer numerical contact instabilities while maintaining useful manipulation. |

Do not tell a retrospective story in which every discovery originated from RL. Some were discovered in scripted and isolated contact tests. Use the actual sequence of observations.

## Evidence and design hypotheses

The following is a working synthesis of the exploratory reports, not a list of final contributions.

| Observation | Design implication and limitation |
|---|---|
| Continuous PIP coverage removes nearly all rigid load transfer in the relevant scripted conditions, including comparisons within common load bins. | Control the load path by shielding exposed rigid structures. Load bins are not controlled-load experiments. MCP exposure remains. Legitimate off-pad contact is not itself a numerical error. |
| Identical surfaces with different collider decompositions produce different point-contact stiffness, normals and motion. | Favor physical surfaces that admit faithful, simple collision representations. Physical continuity is not numerical continuity. Artificial seams and true physical edges must be distinguished. |
| Flat pads show good held-out indentation agreement with hydroelastic after fitting one stiffness; domes often give the same one-point representation to different objects. | Test whether a useful morphology preserves object-dependent contact mechanics in sparse contact representations. Contact count as a proxy for physical patch area is a hypothesis, not a universal law. |
| Several one-direction crowns and half-elliptical sections suffer through-pad or lost-object failures. | Separate suspected contact-generation failures from calibration error. Confirm mechanisms with contact-level records; do not rank these large errors as ordinary calibration residuals. |
| Texture increases contact count but has not consistently beaten a calibrated smooth baseline. | More contacts are not inherently better. Test torsional/rolling benefits only when justified; no broad texture optimization without evidence. |
| Load-driven through-pad intrusion occurs even with one collider. Thicker pads can prevent backing intrusion without improving indentation error. | Treat local thickness as a physical tolerance, not a fidelity improvement. Test calibrated stiffness and realistic loading before attributing this failure to seams or articulation. |
| The continuous-pad walk policy has persistent severe penetration across checkpoints and tested relaxation times. | Coverage is insufficient; mine and isolate remaining failures. One seed and counterfactual performance changes do not establish causal exploitation. The actual edge-failure reproduction and successful fidelity-improving redesign remain open. |
| Hydroelastic is comparatively insensitive to decomposition in static tests and some successful dynamic tests, but also loses objects in some configurations. | Use it for diagnosis and model comparison, not as ground truth. Physical measurements are needed to establish fidelity. |

The human-like half-elliptical pad remains the existing prototype reference, not a mandated final shape. Flat, shallow dome, rounded-flat and other physically useful candidates should be compared at matched mechanical requirements. The potential conflict between simulatability and manipulability is central, not something to hide.

## What is measured

Distinguish these quantities rather than treating reduced penetration as synonymous with accuracy.

| Quantity | Meaning |
|---|---|
| Physical validity | Rigid intrusion and deformation beyond a physically justified allowance; judge pad overlap against local thickness and, where possible, measured load-dependent compression. |
| Contact generation and retention | Missing, lost or spurious contacts; report failures separately from conditional response errors. |
| Contact fidelity | Force–indentation, force direction, resultant wrench and motion relative to a validated physical reference. |
| Calibration generalization | Held-out error after a limited calibration; freeze parameters across loads, objects and orientations. |
| Numerical stability | Contact-induced oscillation, artificial chatter, repeated unintended contact loss, force or velocity spikes, solver divergence and non-finite states. Measure their frequency, severity and recovery under representative loads and learned-policy exploration. Distinguish numerical artifacts from physically valid impacts, slip, oscillation and contact transitions. |
| Numerical robustness | Response variation with legitimate numerical settings and equivalent collision representations. Do not confuse numerical uncertainty with real material/friction variation. |
| Load path | Rigid impulse, mixed support and location of contacts; measures exposure, not physical error by itself. |
| Capability and cost | Useful grasp/manipulation, ROM, bridge mechanics, throughput and memory. |

### Success criteria

A successful morphology must jointly support:

- Physically admissible and faithful contact: no systematic nonphysical penetration, spurious contact forces or unrealistic compliance within the tested operating envelope.
- Numerically stable contact: reduced artificial force oscillation, contact-induced divergence and other numerical instabilities under realistic loading and policy exploration.
- Reliable contact generation and retention where contact is physically expected.
- Preserved useful manipulation capability and mechanical realizability.
- Reliable performance with the inexpensive point-contact pipeline and ordinary task rewards, without requiring specialized anti-penetration or anti-instability reward terms, or a more expensive contact model.

These are design and validation targets, not guarantees or established results. A stable but physically incorrect contact is not sufficient; neither is an accurate nominal response that becomes numerically unstable. Legitimate contact transitions and physical instabilities are not failures merely because they produce motion or force variation.

Report unconditional failures and conditional errors together. Do not claim fidelity from agreement between two unvalidated simulators. A physically valid trajectory is necessary, not sufficient, for successful sim-to-real transfer.

## The role of learning

RL is both an evaluation tool and a way to discover morphology failure modes.

1. Train or reuse a task policy under the existing point-contact pipeline.
2. Audit trajectories independently of the simulator contact list.
3. Locate recurring invalid contact configurations and record the preceding states, loads and actions.
4. Reproduce a representative failure in a minimal contact scene and distinguish competing causes.
5. Redesign the physical interface, test the intervention in the minimal scene, then re-evaluate useful manipulation with a fresh policy.

This is a research loop, not a completed result. A policy encountering invalid contacts is not proof that it needs them to succeed. Changed morphology or contact stiffness also changes legitimate dynamics.

As a bounded exploratory extension, use RL-based adversarial morphology stress testing: an ordinary PPO policy with a failure-discovery objective (e.g., rigid intrusion, contact loss under load, or contact-induced numerical instability), subject to realistic actuator, load and task-relevant state constraints. Compare against scripted and random exploration if making a discovery-efficiency claim. Do not reward trivial crushing or contact avoidance. Validate discovered states offline. No new adversarial learning algorithm, automated morphology optimization or general-purpose stress-testing methodology is required for this paper.

The primary morphology comparison uses task rewards unchanged, equal training budgets and independent seeds. Record numerical contact failures as well as physical violations; do not silently exclude diverged episodes or count a policy that avoids useful contact as successful. Keep the earlier policy audit as motivation; the old bar-cover experiment is a sensitivity result, not proof that shielding improves manipulation.

## Simulator roles and computational budget

- Main training environment: Isaac Lab / Newton 1.6.1 / MuJoCo-Warp point contact, unless a documented implementation change is justified.
- Newton 1.9 hydroelastic and other reference solvers: isolated contact diagnosis, controlled comparisons and selected trajectory/state replay. Full hydroelastic PPO training is not required.
- Compare common point-contact settings and reasonably calibrated per-morphology settings; the distinction matters.
- Preserve the computational-budget motivation with measured throughput, memory and supported batch size under controlled configurations. Report hardware, scene, timestep, buffer, warm-up and synchronization. Recent throughput numbers must be tied to the measured configuration and committed data before use as manuscript evidence.
- Use physical coupon measurements or validated FEM to establish physical fidelity. Hydroelastic alone establishes model agreement.

## Hardware realization

CoDe v1 (8 mm pivots, pad extension 0, convergence run_004) is the current reference hand. Maintain the fingertip wrap and existing MCP housing decision unless explicitly changed; disclose remaining MCP exposure. V1/B and other existing hand IDs remain in code and data, not as substitute names for physical configurations.

Use the three joint-surface names pad-void-pad, pad-joint-pad and continuous pad. Keep the articulation names separate: 2R-DD, 2R-remote and CFL.

Remote actuation frees space; polycentric articulation can make that space usable over a larger range. The bridge comparison must allow a properly designed revolute cover, matched finger length, material, thickness, mounting and ROM requirements. Compare strain, parasitic torque, outward bulging, load-bearing stiffness, accessible rigid area and achieved ROM. The current elastica results support some mechanical advantages, not universally smaller strain. External contact loading and a properly optimized remote-revolute baseline remain important.

The CFL is an enabling mechanism, not a new contribution. Do not optimize a complicated bridge before deciding what contact surface is worth realizing.

## Candidate contributions (targets, not established results)

1. **Failure diagnosis.** Show how learned manipulation exposes contact-model and morphology failure modes, and explain representative cases with controlled contact mechanics.
2. **Contact morphology design principles.** Determine how physical geometry, load path and collision representation affect point-contact fidelity and calibration generalization, including the trade-off with manipulation capability.
3. **Realization and learning validation.** Verify mechanical feasibility and physical pad response in Studies 1–2, and demonstrate in simulation that at least one diagnosis-driven redesign reduces invalid learned contacts and numerical contact failures while preserving useful manipulation capability at comparable computational budget (Studies 3–4).

The first contribution is not a claim of novelty in RL auditing or stress testing itself. The second is not a claim that flat pads or continuous skins are new. The third must be supported by actual redesign and validation, not simply a thicker pad crossing a different threshold.

## Study priorities

**Every study ends in a robot-facing result.** Stay in Touch is a robot hand paper, not a contact-mechanics paper. Each study must yield a result a robotics reader grasps without contact-mechanics background: what the hand, its pads or its learned behaviour do differently, in hand terms (grasp, push, roll, slip, what the object touches, what the policy does). Contact-level quantities (depth, contact count, solver rows) explain that result; they are not the result.

| Study | Robot-facing result it must yield |
|---|---|
| 0 | Why a simulated hand pushes an object into its pad: the depth grows with grip force and with a lighter object, on a pad and on a rigid link alike |
| 1 | With a continuous pad, the object stops touching the hand's joint and servo housing during grasps and squeezes |
| 2 | Which pad surface lets the simulated hand tell objects and push directions apart as a real pad would (e.g. a hull pad makes a cylinder and a bar feel like the same point; whether a grasped object stays put when pushed sideways) |
| 3 | Learned policies on the redesigned hand produce fewer physically impossible hand–object states |
| 4 | The redesigned hand still learns and performs the tasks |

**Study 0 — Contact mechanics and numerical representation** is the formal analytical foundation ([report](../report/SiT/study0/study0.md), [formulation](../report/SiT/study0/formulation.md)). Separate collision generation from constraint force resolution, derive single-contact relaxation, explain the role of contact geometry and multiplicity, and diagnose dynamic and numerical failures. This connects directly to Study 1 (where contact occurs) and Study 2 (how contact is represented). Native MJWarp and Newton-supplied contacts must be identified separately; contact counts and stability findings are implementation-specific. Study 0 consolidates existing evidence; targeted diagnostic closure remains.

**Study 1 — Continuous contact coverage and load paths** is now a formal study ([report](../report/SiT/study1/study1.md), [formulation](../report/SiT/study1/formulation.md)). It addresses where contact occurs: rigid exposure, mixed support, load-conditioned results, computational cost and mechanical realization. The core simulation evidence is consolidated; bridge loading, fair remote-revolute cover comparison and physical validation remain open. It does not establish that continuous coverage alone provides faithful or stable learned contact.

**Study 2 — Contact morphology and representation** is a formal study ([report](../report/SiT/study2/study2.md), [formulation](../report/SiT/study2/formulation.md), [evidence inventory](../report/SiT/study2/evidence_inventory.md)): how does contact morphology affect how faithfully and reliably inexpensive point contact represents contact? A 2 × 3 comparison of three design strategies, convex (the B set's half-ellipse), rounded flat and sine-wave (V1W), under point contact and hydroelastic (a comparison model, not ground truth), with nominal and calibrated point contact, a shared controlled suite (static, object, directional, location, mass, transient, rolling/sliding, torsion, cost) and coupons for physical fidelity. The central analysis is the morphology × contact-model interaction. Existing A5–A7, Track B, C2/C2b, V1W and E1 results are consolidated as primary, supporting or exploratory evidence; no morphology is selected yet.

**Study 3 — Learning-driven contact reliability** ([plan](../report/SiT/study3/study3.md)): how much can we trust the designed contact under learned-policy exploration?

**Study 4 — Manipulation capability** ([plan](../report/SiT/study4/study4.md)): can we still manipulate effectively? Compare RL task performance, learning curves and held-out manipulation conditions under comparable training budgets, alongside contact reliability and computation. Study 3 addresses reliability and Study 4 addresses utility; they may share training and evaluation trajectories.

Physical verification belongs to Study 1 (fabricated bridge, loading and ROM) and Study 2 (measured pad response and physical fidelity). Study 4 is simulation-based; hardware manipulation and actual policy transfer remain reach goals. Simulation success does not establish real-world manipulation.

Studies 2–4 are short research plans, not formalized results or fixed protocols. Keep historical SiT 0–5 identifiers and track records for traceability; the current report numbering does not silently renumber the manuscript. The following priorities apply to the remaining research.

The central question for the remaining work: **what makes a contact numerically unreliable, and how can physical design prevent it?**

| Priority | Work | Study |
|---|---|---|
| P0 | Define the numerical stability measurands (separate failure modes, per physics substep; no single score). | 0 |
| P0 | Controlled experiments with a known physical response (indentation, step load, sliding, rolling, seam traversal, opposing contacts, moving articulation); establish which events are numerical artifacts and the criteria for Study 3. | 2 |
| P0 | Compare morphologies for fidelity and stability: contact-generation diagnostics (native MJWarp as well as Newton contacts), physical pad coupons (flat, shallow dome, directional crown, half-ellipse, rounded-flat; fit on one sphere/load, test held-out indenters, loads and orientations), and at least one mechanism-driven intervention beyond allowable thickness, against calibrated baselines. | 2 |
| P1 | Select promising morphologies. | 2 |
| P1 | Prepare the RL training environment (B-set finger-walk training configurations, smoke test). | 3·4 |
| P1 | RL-based failure discovery (task RL; bounded adversarial RL optional). | 3 |
| P1 | Reproduce discovered failures, including the tilted-cylinder edge failure, in minimal scenes and redesign. | 2 |
| P1 | Independent reliability validation on trajectories separate from discovery. | 3 |
| P1 | Manipulation capability under comparable budgets. | 4 |
| P1 | Complete the mechanical realization comparison and bridge fabrication/loading/ROM verification. | 1 |
| Reach | Hardware manipulation and actual sim-to-real transfer; separate from coupon validation. | — |

Do not pursue every experimental branch. The decisive result is a physically useful interface whose response is more faithfully represented by the inexpensive simulator, with a corresponding reduction in invalid learned contact and contact-induced numerical instability. If that result fails, revise the design hypothesis or narrow the claim.

## What is not claimed

- No new simulator, solver, learning algorithm, hand architecture, universal morphology optimization method or first-ever claim.
- No proof that continuous coverage alone solves physical validity, that flat pads are universally superior, or that contact count is physical contact area.
- No claim that revolute joints cannot carry continuous pads.
- No claim that hydroelastic is exact or that a reduction in simulator discrepancy establishes physical accuracy.
- No causal claim of policy exploitation without an intervention that distinguishes it from changes in legitimate dynamics.
- No real-world manipulation or transfer claim without corresponding hardware evidence.

## Relation to Keep in Touch

Keep in Touch (RSS 2027, paper-rss/, submitted manuscript de2f6c0) remains a separate paper.

| | Keep in Touch | Stay in Touch |
|---|---|---|
| Question | How can interfaces be redesigned without disrupting learned contact motion? | Which interfaces are compatible with reliable inexpensive simulation and physically valid learned manipulation? |
| Contribution | Contact-centric articulation and design freedom | Simulation-aware contact design and validation |
| Role of learning | Policy reuse after interface redesign | Failure discovery and evaluation |
| Role of CFL | Main architectural contribution | Enabling platform |

Cite the existing results on remote actuation, pole placement, pad clearance and contact motion preservation; do not reclaim them as new. The broader learning-driven morphology discovery methodology may become a separate study if justified, but SiT only needs a bounded demonstration of its value in contact design.

## What would challenge the thesis

Calibration alone suffices for all relevant morphologies; a numerical representation change removes the problem without hardware redesign; improvements are obtained only by reducing manipulation capability; the physical reference contradicts simulator agreement; the redesigned interface cannot be built or loaded; failures remain unchanged after redesign; findings do not generalize beyond a particular configuration. Pursue these tests explicitly.

## Open decisions

- Which surface offers the best simulatability–manipulability trade-off?
- Which contact-generation failures are implementation-specific and which are robust design concerns?
- Can a targeted redesign improve fidelity and prevent the actual RL edge failures, rather than merely shielding a backing surface?
- What is the smallest useful RL stress-testing demonstration?
- How should the MCP termination and bridge be physically implemented once the target surface is selected?

Keep the paper focused: make pads that learned policies cannot easily use in physically impossible ways or drive into numerical contact instability. Let the experiments determine which pad design achieves that goal.
