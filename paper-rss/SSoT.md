# Keep in Touch — Research Objective

The mathematical background of the paper and what each experiment verifies, as the manuscript states them. The direction is in [north-star.md](north-star.md), which also names the manuscript commit these files follow. Locations (Sec., Eq., Fig., Table) refer to the manuscript.

Hand names: $O$ (the original hand), CoDe, Skeleton, Coverage (the three redesigns, each named after its objective). Mechanism names: at-joint, remote, RCJ, CFL.

## 1. The pole (Sec. III-A)

- The finger moves in a plane. The distal phalanx reaches any flexion $q>0$ from full extension by rotating by $q$ about a point $\mathbf p(q)$, the finite-displacement pole.
- A revolute joint's pole stays at its axis. The pole of a rolling-contact joint or a linkage need not coincide with a physical pin and can move with flexion.
- Reachable poles (Fig. 2(a), for $q\in[0,120^\circ]$): a rolling-contact joint keeps its pole at most $r\tan(q/4)$ below the rollers' contact point ($r$: roller radius); the crossed four-bar linkage (CFL) reaches the contact surfaces of thick interfaces.
- Pole placement governs both interface clearance (§2) and contact motion (§3).

## 2. Interface clearance: the gap relation (Eq. 1)

- The link line is the line through the joints of the extended finger. Both contact surfaces lie at depth $t$ below it, and the pole lies midway between their facing ends.
- $G$ is the gap between the contact surfaces, $q_{\mathrm{req}}$ the required flexion, $p_z(q)$ the pole's depth below the link line, and $[x]_+=\max(x,0)$.
- Flexing to $q_{\mathrm{req}}$ without collision needs

  $$G \geq \max_{0<q\leq q_{\mathrm{req}}} 2\,[\,t-p_z(q)\,]_+\tan\frac{q}{2}.$$

- Moving the pole toward the contact surfaces reduces the required gap.
- For a revolute joint, a thicker interface therefore needs a wider gap between the proximal and distal pads to reach the same flexion, which leaves less of the phalanges for contact.

## 3. Contact motion (Eq. 2)

- In a frame fixed to the proximal contact surface, a distal contact point starting at $\mathbf c_0$ moves as $\mathbf c(q)=\mathbf p(q)+R_q(\mathbf c_0-\mathbf p(q))$, with $R_q$ the rotation by $q$.
- For a reference design $M_0$ and a redesign $M$ with the same extended finger length and the same $\mathbf c_0$,

  $$\lVert\mathbf c(M,q)-\mathbf c(M_0,q)\rVert = 2\sin\frac{q}{2}\,\lVert\Delta\mathbf p(q)\rVert,\qquad \Delta\mathbf p(q)=\mathbf p(M,q)-\mathbf p(M_0,q).$$

- Preserving the pole relative to the proximal contact surface preserves contact motion.
- As the contact surface deepens, the pole must move with it to preserve contact motion, which changes the skeleton motion (Fig. 2(b)). CoDe prioritizes contact motion over skeleton motion.
- A revolute joint's pivot and a rolling-contact joint's rolling geometry constrain where their poles can lie. A linkage can place its pole near the contact surfaces while keeping its pivots outside the interfaces; the paper therefore adopts the CFL.

## 4. The CoDe finger (Sec. III-B, Fig. 2(b))

- A CFL at the proximal interphalangeal (PIP) joint, with proximal pivots $A$, $A'$ and distal pivots $B$, $B'$.
- The PIP servo sits on the back of the proximal phalanx, which frees the palm-side space that joint-mounted servos occupy.
- The servo drives link $A'B$; together with $AB'$ it determines the distal phalanx pose through loop closure.
- A second servo drives the metacarpophalangeal (MCP) joint directly.
- Tracked points: the distal contact point $\mathbf c(q)$ and the fingertip $\mathbf s(q)$.

## 5. Measures

**Coverage (Eq. 3, Fig. 3(b)).** How much of both pads can hold an object when the finger is flexed.

- At flexion $q$ the lines along the two contact surfaces meet at a point $X$; an inscribed cylinder touches both surfaces at the same distance $s$ from $X$.
- $T_1$, $T_2$ are the ranges of $s$ over which each surface is available, and $\ell(q)$ is the finger length along its phalanges:

  $$C(q)=\frac{2\,|T_1\cap T_2|}{\ell(q)}.$$

- $\bar C$ is the mean of $C$ at $90^\circ$, $q_{\mathrm{req}}$ and their midpoint; it is $C(90^\circ)$ when $q_{\mathrm{req}}=90^\circ$.

**Motion measures.** Each tracks one point relative to one frame, and is the maximum distance between that point's positions on a redesign $M$ and on a reference $M_0$ at matched flexion over $0\leq q\leq q_{\mathrm{req}}$.

| Measure | Point | Relative to | Name in the text |
|---|---|---|---|
| $\Delta_{\mathrm{prox}}$ | distal contact point $\mathbf c(q)$ | proximal contact surface | contact motion distortion |
| $\Delta_{\mathrm{base}}$ | distal contact point $\mathbf c(q)$ | the hand (for objects fixed relative to the palm) | — |
| $\Delta_{\mathrm{skel}}$ | fingertip $\mathbf s(q)$ | the hand | skeleton motion distortion |

- $\Delta t$ is the change in contact-surface depth $t$ in a redesign; it shifts the proximal contact surface relative to the palm.

## 6. The design problem (Eqs. 4-5)

For a given interface thickness and required flexion $q_{\mathrm{req}}$:

$$\min_M\ \mathbf f(M)\quad\text{s.t.}\quad \ell_M(0)=\ell_{M_0}(0),\qquad \mathbf g_M(q)\leq\mathbf 0\ \ \forall q\in[0,q_{\mathrm{req}}].$$

- $\ell_M(0)$ is the extended finger length; $\mathbf g_M$ collects the collision and mechanism-specific constraints. Every design uses the same servo model.
- Three design approaches differ only in their objectives:

| Approach | $\mathbf f(M)$ |
|---|---|
| Coverage | $-\bar C(M)$ |
| Skeleton | $\big(\Delta_{\mathrm{skel}}(M),\,-\bar C(M)\big)$ |
| CoDe | $\big(\Delta_{\mathrm{prox}}(M),\,\Delta_{\mathrm{base}}(M),\,-\bar C(M)\big)$ |

- Each problem is solved with NSGA-II. A Pareto front consists of designs for which improving one objective requires worsening another.

## 7. What is verified

### 7.1 Mechanism comparison (Sec. III-C, Fig. 3)

Setup.

- Four articulation mechanisms under the design problem: a servo-at-joint revolute joint (at-joint), its belt-driven counterpart (remote), an equal-radius rolling-contact joint (RCJ), and the CFL. The remote design isolates the effect of servo placement.
- Interface thicknesses 3, 5, 7 and 9 mm; $q_{\mathrm{req}}\in\{90^\circ,120^\circ,150^\circ\}$.
- Clearance is compared with each mechanism's Coverage design.
- Contact motion is compared by redesigning each mechanism from its own 3 mm Coverage design with the CoDe objective and selecting the highest-coverage design on each Pareto front.

The fixed-axis bound (Eq. 6). For a revolute joint whose axis stays at a fixed depth in the hand, a depth change $\Delta t$ shifts the pole by $\Delta t$ relative to the contact surface. For matched initial contact points, Eq. 2 gives

$$\Delta_{\mathrm{prox}} \geq 2\sin\frac{q_{\mathrm{req}}}{2}\,|\Delta t|.$$

Results.

- Relocating the servo frees space but does not change the gap a fixed joint axis requires. The remote design matches or exceeds the CFL's coverage only at lower flexion and with thinner interfaces; beyond that the required gap limits it (Fig. 3(c)).
- Where feasible, the RCJ has lower coverage than the CFL, which suggests that pole mobility alone is insufficient.
- The CFL improves coverage over the at-joint design by 2.4-14.6 percentage points in all ten conditions where both are feasible (Sec. III-C).
- The RCJ's $\Delta_{\mathrm{prox}}$ falls below the bound in most conditions; the CFL has the lowest $\Delta_{\mathrm{prox}}$ in all nine redesign conditions (Fig. 3(d)).
- At-joint redesigns that fall below the bound have initial contact points that differ from their reference designs'; infeasible designs are marked (Fig. 3 caption).
- Conclusion: placing the pole near the contact surfaces improves clearance while preserving contact motion.

### 7.2 Experiments: setup (Sec. IV Setup)

The question: to evaluate the effect of a contact interface without adapting the control, what should a finger redesign preserve?

- Q1. Which changes in motion account for the distortion of the measured interface effect?
- Q2. How does this distortion arise, and how does it vary across contact conditions?
- Q3. Which motion should be preserved to reuse a learned policy on a redesigned hand?

The results are preliminary and come from simulation: MuJoCo Warp (MJWarp) in Newton, and Drake.

**Hands.**

- $O$ uses CFL fingers with 3 mm contact interfaces. All redesigns keep the CFL and differ only in their design objectives.
- Redesigns for 5, 7 and 9 mm interfaces at $q_{\mathrm{req}}=120^\circ$; each objective of §6 yields one optimized redesign: Coverage, Skeleton, CoDe.
- A correlation set of 5-9 mm redesigns separates the effects of contact and skeleton motion. It includes the Coverage designs but not Skeleton or CoDe. It holds high-coverage redesigns with $\Delta_{\mathrm{prox}}$ from 0.4 to 5.4 mm and $\Delta_{\mathrm{skel}}$ low or high at each level (Fig. 4 caption).
- The three redesigns and the correlation set are fixed from design metrics before any simulation (Fig. 4 caption).

**Command.**

- Each hand runs $O$'s impedance setpoint, which acts like a spring pulling each joint toward a target flexion, across the same object placements.
- The setpoint is defined in flexion $q$. Each hand maps it to its servo angle through its own $\theta_H(q)$ and scales the servo gain by $(d\theta_H/dq)^{-2}$, so every hand has the same flexion stiffness.

**Effect distortion.**

- Within each hand the geometry and command stay fixed and only the interface properties change, by default friction from 1.3 to 2.0.
- $D_H$ is the interface effect on hand $H$: the change in task outcome between the two interface conditions. $D_O$ is the same on the original hand with the same command.
- $E=\operatorname{median}\big(|D_H-D_O|/|D_O|\big)$ over the placements where $|D_O|$ exceeds the outcome's resolution.
- Reading: a relative distortion of 50% at a placement means the redesign measures an effect 0.5 or 1.5 times that of $O$, not a 50% loss in performance; a sign reversal exceeds 100%.
- Reference level: $O$ under a perturbed command gives $E\leq 6\%$.

**Tasks with setpoint commands.**

- Main task, the power-grasp hold: three fingers close on a cylinder and an increasing load pulls it out; the outcome is the pull-out load.
- It runs on the full hand in Isaac Lab with MJWarp under point contact, and with a single finger in Drake under point and hydroelastic contact (the latter distributes pressure over a contact patch).
- Three more tasks: grasp acquisition (drawing a cylinder into the grasp), a pad-turned dial (turning a sprung dial with the distal pad), a box pivot (dragging the top of a box).

**Tasks with learned policies.**

- PPO policies are trained on $O$ in MJWarp for three tasks: rolling a cylinder along the pads, turning a dial with the fingertip, rotating a cube with the whole hand.
- Observations: joint positions, the previous action, the object's state (cylinder position on the pads, dial angle, or cube pose relative to its goal), and fingertip contact for rolling and dial turning. Actions: joint targets.
- The policies are evaluated on the redesigned hands in MJWarp and Drake without adaptation.
- Task deviation: $|Y_H-Y_O|/|Y_O|$, with $Y_H$ the reused policy's score on hand $H$ and $Y_O$ its score on $O$.

**Predictions.** If contact motion sets the distortion, $E$ rises with $\Delta_{\mathrm{prox}}$ at equal $\Delta_{\mathrm{skel}}$ (Q1), and it arises mainly through a changed contact force that a reused command does not set (Q2). Skeleton should distort least by $\Delta_{\mathrm{skel}}$, CoDe by $\Delta_{\mathrm{prox}}$.

### 7.3 The 7 mm redesigns (Table I)

| | CoDe | Skeleton | Coverage |
|---|---|---|---|
| **Change from $O$ (mm)** | | | |
| $\Delta_{\mathrm{prox}}$ | 1.1 | 6.6 | 3.9 |
| $\Delta_{\mathrm{base}}$ | 1.1 | 4.0 | 4.3 |
| $\Delta_{\mathrm{skel}}$ | 4.8 | 0.3 | 3.4 |
| **$E$ (%), power-grasp hold** | | | |
| MJWarp point, $\mu$ 1.3 to 2.0 | 10 | 222 | 124 |
| MJWarp point, $k$ 2.5 to 1 kN/m | 8 | 239 | 173 |
| MJWarp point, $\mu$ 1.3 to 2.0, soft contact | 10 | 208 | 129 |
| Drake point, $\mu$ 1.3 to 2.0 | 8 | 86 | 72 |
| Drake hydroelastic, $\mu$ 1.3 to 2.0 | 13 | 388 | 254 |
| Drake hydroelastic, $\mu$ 1.3 to 2.0, soft contact | 17 | 490 | 347 |
| Drake, $\mu$ 1.3 to 2.0, deformable pad | 21 | 159 | 103 |
| MJWarp, joint-torque command | 11 | 37 | 28 |
| MJWarp, matched contact force (oracle) | 2 | 10 | 7 |
| **Task deviation (%), Drake point (hydroelastic)** | | | |
| Power-grasp hold | 8 (17) | 113 (239) | 92 (174) |
| Grasp acquisition | 15 (15) | 65 (67) | 71 (64) |
| Pad-turned dial | 11 (6) | 31 (22) | 33 (18) |
| Box pivot | 4 (4) | 13 (12) | 10 (11) |

CoDe is lowest in every $E$ and task-deviation row.

### 7.4 Q1: contact motion correlates with effect distortion (Sec. IV Q1, Fig. 4)

- A redesign can reverse the measured effect. A more compliant interface reduces the pull-out load on $O$ by 41%; CoDe measures a similar 39% reduction; Coverage reports a 48% increase.
- Preserving skeleton motion alone does not prevent the distortion. Skeleton keeps the fingertip path within 0.3 mm, but its contact motion differs by 6.6 mm and its distortion exceeds Coverage's.
- Over the correlation set in the MJWarp hold, contact motion distortion correlates with $E$ after controlling for skeleton motion: partial $\rho=0.88$ over 15 redesigns for friction and 0.91 over 14 for stiffness, $p<0.001$.
- When $O$'s joint torques are replayed instead, skeleton motion distortion also correlates with $E$.
- In the four Drake setpoint tasks, $E$ increases with $\Delta_{\mathrm{prox}}$ under both contact models; the Spearman correlations are significant ($p<0.05$) except for the pivot and the hydroelastic dial. Fig. 4 plots $E$ against $\Delta_{\mathrm{prox}}$ and $\Delta_{\mathrm{skel}}$; $n=16$ redesigns in the hold and 18 in the other tasks.
- CoDe's own distortion grows with its remaining $\Delta_{\mathrm{prox}}$: 4, 10, 38% at 0.3, 1.1, 2.4 mm for 5, 7, 9 mm, against 120-236% for Skeleton and 52-124% for Coverage.
- Conclusion: preserving contact motion, not skeleton motion, keeps the measured interface effect.

### 7.5 Q2: the distortion arises through contact forces (Sec. IV Q2, Table I)

- Mechanism: a redesigned finger can touch the object at a different flexion angle, which loads the setpoint's spring differently and gives a different contact force under the same command.
- An oracle command that matches $O$'s contact force reduces $E$ to 2-10%, which suggests that changes in contact force account for most of the distortion.
- The oracle needs contact-force feedback, which joint sensing alone does not give. In a multi-contact grasp the joint torques $\tau=J^\top\mathbf f_c$ ($J$: contact Jacobian) do not uniquely determine the contact forces $\mathbf f_c$, so equal torques need not give equal contact forces across redesigns.
- Retargeting the setpoint to $O$'s contact reduces the distortion in the Drake point-contact hold from 86% to 33% for Skeleton and from 72% to 26% for Coverage, still above CoDe's 8% without retargeting.
- Without force feedback, CoDe has the lowest median distortion across the tested interface properties, contact models and commands.
- Which contact motion matters depends on how the object is constrained: placed relative to the proximal contact surface, the distortion follows $\Delta_{\mathrm{prox}}$; fixed relative to the palm, it follows $\Delta_{\mathrm{base}}$ (partial $\rho=0.68$ in the box pivot). This motivates CoDe's $\Delta_{\mathrm{base}}$ objective.
- Conclusion: preserving the motion at the contact that holds the object keeps the reused command's force.

### 7.6 Q3: policy reuse depends on the task-relevant contact (Sec. IV Q3, Fig. 5)

| Task | Depends on | Outcome on the 7 mm redesigns |
|---|---|---|
| Cylinder rolling | contact motion ($\Delta_{\mathrm{prox}}$) | Skeleton deviates by 98% despite matching the original fingertip path |
| Fingertip dial turning | fingertip path ($\Delta_{\mathrm{skel}}$) | Skeleton deviates least; CoDe deviates most |
| Cube rotation | proximal contact surface's depth change $\Delta t$ | CoDe deviates least ($\Delta t$ of 1 versus 4 mm) |

- If skeleton motion alone mattered, Skeleton would deviate least in every task; it does not.
- Across the 7 mm redesigns, each task's deviation correlates with the change at its contact ($\rho=0.85$-$0.90$, Spearman, MJWarp, $n=9$-$11$ redesigns); the other two measures correlate more weakly or negatively.
- Each task's least-deviating redesign is the same in Drake under both contact models.
- Fig. 5 shows the task deviation from $O$ in the same simulator for each task score (distance, dial turn, cube turn), averaged over five seeds that learned the task on $O$, with $O$'s own MJWarp-to-Drake deviation as a reference.
- Conclusion: policy reuse requires preserving the motion at the task's contact.

## 8. Hardware (Sec. IV Hardware, Fig. 6): placeholder

- The manuscript's Hardware subsection and Fig. 6 are marked as dummies until the bench and the hand are run; none of their numbers or conclusions is a result, and none is repeated here.
- The planned test, as the manuscript describes it: $O$, CoDe and Skeleton fingers for the CoDe Hand, each exchanged as one module; on the bench, the tracked contact motion of each finger against its model; the pull-out effect distortion with two interfaces of equal thickness, on hardware beside simulation, with $O$ against its own repeated trials as the reference; the task deviation of a policy learned on $O$ on each finger.
- What exists: the CoDe Hand prototype (Fig. 1(a)).

## 9. Open inconsistencies in the manuscript

1. **Hardware status.** Sec. IV says the results are preliminary and simulated, and Sec. V says the evidence is simulated and that building the CoDe and Skeleton fingers is the next goal. The Hardware subsection says the fingers were built and reports measurements (placeholder text), and its closing sentence states that hardware keeps the simulated ordering. The two cannot both stand once the placeholder is filled or removed.
2. **Task deviation for setpoint tasks.** Task deviation is defined for a reused policy's score, yet Table I reports it for the four setpoint tasks without saying what the score is. For the Drake hold the table gives both $E$ (8, 86, 72; hydroelastic 13, 388, 254) and a task deviation (8 (17), 113 (239), 92 (174)), and the text does not say how the two differ.
3. **Rows of Table I not described in the text.** "Soft contact" and "deformable pad" appear only in the table. The stiffness change ($k$) is named only there; the text says "a more compliant interface".
4. **Simulator naming.** MJWarp is introduced as running in Newton, while the hold is said to run in Isaac Lab with MJWarp; the relation between the two is not stated.
5. **Cube rotation's measure.** Q3 ties cube rotation to the depth change $\Delta t$ (1 versus 4 mm), while Fig. 5 reports a correlation with "motion distortion at each task's contact" and Table I lists $\Delta_{\mathrm{base}}$ (1.1 versus 4.0 and 4.3 mm), not $\Delta t$. Which quantity the correlation uses for the cube is not stated.
