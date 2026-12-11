# Study 0 formulation — Contact mechanics and numerical representation

2026-12-11. Formal analytical foundation for [Study 1](../study1/study1.md) (where contact occurs) and the planned Study 2 (how contact is represented). The formulation organizes existing evidence and identifies tests still needed; it is not a preregistration.

## Research question

How does the inexpensive contact model used in learned manipulation turn physical geometry into contact constraints and forces? Which failure mechanisms can be mitigated by physical morphology instead of a more expensive contact model?

## 1. Geometry to contact constraints

Let M denote the physical interface, C(M) its collision representation, x the configuration of hand and object, and P the selected collision pipeline.

$$
\mathcal K = \mathcal P(C(M), x)
= \{(g_i,p_i,n_i,r_i,\theta_i)\}_{i=1}^{N_c}.
$$

Each contact is associated with a geom pair g, position p, normal n, signed residual r (including the active-contact offset where applicable), and effective pair parameters theta. Candidate pair filtering, narrowphase, contact generation/reduction, and buffer allocation determine this set. A point contact can include tangential and torsional friction; it is not necessarily a single scalar force. Surface area is not integrated explicitly by the point-contact detector. The same physical envelope may generate different constraints under different collider decomposition, primitive types, poses or collision implementations.

## 2. Contact constraints to forces

In the MuJoCo formulation, with generalized inertia M_q, constraint Jacobian J and unconstrained acceleration a_u in constraint space,

$$
A=JM_q^{-1}J^\top,\qquad a_c=a_u+Af.
$$

The soft constraint problem can be written as a constrained minimization of the quadratic objective (up to a constant):

$$
f^*=\arg\min_{f\in\Omega}
\frac12 f^\top(A+R)f + (a_u-a_{\rm ref})^\top f .
$$

Omega encodes the admissible constraint forces, including unilateral contact and friction. For an unconstrained minimizer that is feasible, f=(A+R)^{-1}(a_ref-a_u). The regularizer and reference acceleration are

$$
R_{ii}=\frac{1-d_i}{d_i}\hat A_{ii},\qquad
a_{{\rm ref},i}=-b_i v_i-k_i r_i .
$$

Here d is contact impedance; hat A is the solver's approximation, not necessarily the exact diagonal of A. For the positive solref format (time constant tau, damping ratio zeta) and solimp endpoint d_w,

$$
b_i=\frac{2}{d_w\tau},\qquad
k_i=\frac{d_i(r_i)}{d_w^2\tau^2\zeta^2}.
$$

The spring formula applies to a normal position residual, not unchanged to frictional rows. MuJoCo uses a signed residual; define delta=-r>0 for an active penetrating normal contact with zero activation offset.

For a single static active normal row, under a constant load F, equilibrium implies k delta = R F. Thus

$$
\delta=\frac{1-d}{d^2}d_w^2\tau^2\zeta^2\hat A F .
$$

Since hat A approximates an inverse effective mass, delta grows as the pressing object gets lighter at the same force; a physical pad's compression does not depend on the object's mass. If d depends on delta, this is an implicit relation. Beyond the solimp transition width, it reduces to a linear force-depth relation. Effective stiffness is not simply the authored material modulus; it also depends on the constraint parameterization and approximate inverse mass.

This is a static single-row result, not a general dynamic or multi-contact force law. When parameters are supplied via Newton's material ke/kd conversion, verify the resulting MuJoCo parameters before applying it.

## 3. Multi-contact representation and wrench

The contact wrench about an object reference o is

$$
w_o=\sum_i\begin{bmatrix}
F_i\\ (p_i-o)\times F_i+T_i
\end{bmatrix}.
$$

Contact location, normal and friction model matter, not just count. A simplified parallel normal-spring model with identical normals, equal indentation and independent rows gives K_eff approximately sum_i K_i. Actual constraint coupling through A, active sets, moment arms, normal orientations, d(r), friction and contact reduction can break that approximation.

Physical contact area varies continuously with geometry, load and material deformation. The number and distribution of generated points vary with collision algorithms. Whether sparse points preserve the relevant physical wrench and force-depth differences across object shapes is a design hypothesis to test, not an assumption that N_c is proportional to area.

## 4. Fidelity, stability and cost

Separate:

- contact generation/retention (missing, spurious or unstable contact set);
- static force-depth error with valid contact;
- dynamic error (transient overlap, force spikes, unintended chatter or contact loss);
- numerical divergence (non-finite states, solver failure);
- physical exposure (whether rigid structure can carry load, not an error by itself);
- computational cost (candidate pairs, active contacts, constraint rows, buffer capacity, measured throughput).

The refsafe floor tau >= 2 dt applies to the positive-solref configuration studied with the relevant integrator; do not universalize it to other integrators or solvers. Lowering tau or increasing d can reduce static relaxation but changes dynamic response and conditioning. In a redundant contact system A may be rank deficient; reducing R can worsen conditioning, but a specific failure mechanism requires measurements.

Numerical stability is measured as the separate quantities of [study0.md §9](study0.md) (force fluctuation, chatter, contact count variation, unintended contact loss, force and velocity spikes, divergence), recorded per physics substep. Which events are numerical artifacts rather than physical transitions is established in Study 2.

## 5. Design implications and falsification

| Insight | Study 1 | Study 2 |
|---|---|---|
| Finite normal relaxation on both pad and rigid structure | Shield unnecessary rigid load paths | Fit physically appropriate normal response; compare material-specific calibration |
| Geometry determines which geom pairs and normals exist | Control object-accessible joint surfaces | Choose surface profiles and collider representations with stable contact generation |
| Multiple rows can change apparent stiffness/wrench | Avoid unintended mixed support | Preserve object-dependent mechanics with sparse, well-placed contacts |
| Artificial seams and contact dropout affect transients | Coverage alone does not remove numerical seams | Test moving seams, orientation transitions and dynamic stability |
| More contacts consume resources | Compare coverage at equal compute budget | Optimize fidelity/stability under a bounded contact representation, not contact count alone |

If calibration alone, an equivalent collision representation, or a solver-setting change resolves a failure at the same compute and manipulation capability, hardware redesign is not justified for that failure. This study is explanatory; new morphology comparisons and physical validation belong in the subsequent studies.
