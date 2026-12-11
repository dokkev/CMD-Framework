# Survey: task-aware design of robot fingers and hands (for the IROS 2027 design-tool paper)

Compiled 2026-12-09. Every entry below was found by web search and its title, first author and date were confirmed against the arXiv API, the publisher, or the project or institutional page. Venue is "arXiv" when no peer-reviewed venue was confirmed. **[cited in RSS]** means the work is already in `paper-rss/lit_review/refs.bib`.

Our plan, for reference: a 2-DoF (MCP+PIP) finger design tool whose inputs are an interface mesh (pad, skin, tactile sensor), a task spec (flexion range, fingertip force, pad-centric vs tip-centric contact) and an actuator choice (e.g. XM335 vs XC330). It searches over PIP mechanism type (crossed four-bar, RCJ, 2R-DD, 2R-remote) x actuator x dimensions with packaging and self-collision constraints. It maximizes pad coverage and RoM under an MA floor, reports idealized mechanisms as upper bounds, has a GUI, and validates in Drake tasks.

## 1. Task-driven design and co-design of hands, fingers and grippers

| Title | Authors | Venue / year | URL | What they optimize | Closest overlap with our plan |
|---|---|---|---|---|---|
| Data-Driven Optimization for Underactuated Robotic Hands **[cited in RSS]** | Ciocarlie et al. | ICRA 2010 | https://dblp.dagstuhl.de/rec/conf/icra/CiocarlieA10.html | Tendon/spring parameters of an underactuated hand over a grasp set, quasi-static | Task (grasp set) -> mechanism parameters with a force-balance criterion |
| Automated Design of Manipulators for In-Hand Tasks | Hazard et al. | Humanoids 2018 (journal ext. IJHR 2020) | https://www.ri.cmu.edu/publications/automated-design-of-manipulators-for-in-hand-tasks-2 | Hand topology + continuous parameters from task keyframes via chained trajectory optimization | Discrete + continuous design from a task spec, aimed at non-experts |
| Underactuation Design for Tendon-driven Hands via Optimization of Mechanically Realizable Manifolds | Chen et al. | T-RO (arXiv 2019) | https://arxiv.org/abs/1905.11293 | Tendon routes and springs so posture/torque manifolds match desired grasps | Transmission design driven by target grasps and torque balance (our MA floor analogue) |
| Hardware as Policy **[cited in RSS]** | Chen et al. | CoRL 2020 | https://arxiv.org/abs/2008.04460 | Underactuated transmission params co-optimized with RL | Mechanism parameters chosen by task reward |
| Fit2Form **[cited in RSS]** | Ha et al. | CoRL 2020 | https://arxiv.org/abs/2011.06498 | Generative parallel-jaw finger shapes from target object mesh; grasp success/robustness | Mesh input (object, not interface) -> finger geometry |
| Emergent Hand Morphology and Control from Optimizing Robust Grasps of Diverse Objects | Pan et al. | ICRA 2021 | https://arxiv.org/abs/2012.12209 | 185 morphology+control params, Bayesian opt. in learned latent; power/pinch/lateral grasps | Task set defined by grasp taxonomy types, like our power vs tip tasks |
| An End-to-End Differentiable Framework for Contact-Aware Robot Design (DiffHand) **[cited in RSS]** | Xu et al. | RSS 2021 | https://arxiv.org/abs/2107.07501 | Cage-deformed link shapes + kinematics + control via differentiable sim | "Contact-aware" link geometry for a task; no mechanism-type choice |
| Task2Morph | Cai et al. | IROS 2023 | https://arxiv.org/abs/2403.19093 | DiffHand + learned task-feature -> morphology mapping | Explicit task-spec -> morphology mapping, IROS precedent |
| MORPH | He et al. | ICRA 2024 | https://arxiv.org/abs/2309.17227 | Hardware params + RL policy via differentiable NN hardware proxy | Co-design of finger params for manipulation tasks |
| Task-Based Design and Policy Co-Optimization for Tendon-driven Underactuated Kinematic Chains | Islam et al. | arXiv 2024 | https://arxiv.org/abs/2405.14566 | Tendon transmission of a 3-link, 2-actuator chain + RL policy | Underactuated finger transmission chosen per task |
| Design and Control Co-Optimization for ... Dexterous Anthropomorphic Soft Robotic Hands | Mannam et al. | RoboSoft 2024 | https://arxiv.org/abs/2403.09933 | Palm size, link lengths, finger width/thickness + control, GA | Finger thickness / link length as task-driven variables |
| Dynamics-Guided Diffusion Model for Sensor-less Robot Manipulator Design (DGDM) **[cited in RSS]** | Xu et al. | CoRL 2024 | https://arxiv.org/abs/2402.15038 | Diffusion-generated finger shapes guided by a dynamics network | Task-conditioned finger geometry |
| Computational Design of Passive Grippers | Kodnongbua et al. | ACM TOG (SIGGRAPH) 2022 | https://arxiv.org/abs/2306.03174 (DOI 10.1145/3528223.3530162) | Gripper shape + insertion trajectory from object mesh | Mesh-input generative design with a released tool |
| Co-Design of Soft Gripper with Neural Physics | Yi et al. | arXiv 2025 | https://arxiv.org/abs/2505.20404 | Stiffness distribution + grasp pose via neural physics surrogate | Task-driven co-design of a finger's mechanical property |
| Lang2Morph | Qiao et al. | arXiv 2025 | https://arxiv.org/abs/2509.18937 | LLM turns task text into 3D-printable hand morphology | Task-spec-in, hand-out pipeline (text instead of numbers) |
| Learning to Design Soft Hands using Reward Models | Bai et al. | arXiv 2025 | https://arxiv.org/abs/2510.17086 | Tendon-driven soft hand params via CEM + learned reward model | Sample-efficient design search |
| House of Dextra: Cross-embodied Co-design for Dexterous Hands **[cited in RSS]** | Fay et al. | ICLR 2026 | https://arxiv.org/abs/2512.03743 | Joint/finger/palm generation + morphology-conditioned policy; fabricable from accessible parts | Task-specific hand from a discrete design grammar, fab in <24 h |
| Function-based Parametric Co-Design Optimization of Dexterous Hands | Mirzaee et al. | arXiv 2026 | https://arxiv.org/abs/2604.27557 | 28 params: palm, finger kinematics, fingertip geometry, surface-curvature kernels; grasp stability | **Close:** contact-surface geometry as design variables alongside kinematics |
| Generating Robot Hands from Human Demonstrations | Yi et al. | arXiv 2026 | https://arxiv.org/abs/2606.20549 | Tree-structured hand params + joint policy from 4M frames of fingertip motion; task-specific variants use spatial four-bar mimic joints | **Close:** task-specific hands that switch joint realization (revolute vs four-bar) |
| PACT: Posture-Aligned Co-Design Technique | Sasazaki et al. | arXiv 2026 (subm. ICRA 2027) | https://arxiv.org/abs/2610.18443 | Link lengths, offsets, mounts of a 17-servo hand + retargeter; servo-interference and assembly constraints | **Close:** servo packaging/interference as hard constraints in hand optimization |
| Structural Affinity: Coherent Cage-Based Shape Design | Newatia et al. | arXiv 2026 | https://arxiv.org/abs/2610.23173 | LEAP fingertip shapes co-designed with an RL policy (regularized cage deformation) | Fingertip/contact-surface shape for a task |
| Task2Hand: A Contact-Grounded Skill for Parametric Dexterous-Hand Morphology Design | Wang et al. | arXiv 2026 | https://arxiv.org/abs/2611.27967 | Agent "skill" turns a functional brief into a parametric hand; contact, dynamics, learning gates; human in the loop | **Close in spirit:** task brief -> gated, constraint-checked hand design with collision clearing |

## 2. Design tools, GUIs and interactive design systems

| Title | Authors | Venue / year | URL | What they optimize | Closest overlap with our plan |
|---|---|---|---|---|---|
| Computational Design of Linkage-Based Characters | Thomaszewski et al. | ACM TOG (SIGGRAPH) 2014 | https://history.siggraph.org/?p=103544 (DOI 10.1145/2601097.2601143) | User browses linkage topologies; continuous opt. of motion and singularity avoidance | Interactive discrete topology + continuous dimension pipeline |
| LinkEdit: Interactive Linkage Editing using Symbolic Kinematics | Bächer et al. | ACM TOG (SIGGRAPH) 2015 | https://history.siggraph.org/?p=112739 | Interactive edits of planar linkages preserving motion; enclosure-size limits | GUI for linkage dimensions with packaging (enclosure) constraint |
| Interactive Design of 3D-Printable Robotic Creatures | Megaro et al. | ACM TOG (SIGGRAPH Asia) 2015 | https://studios.disneyresearch.com/2015/11/04/interactive-design-of-3d-printable-robotic-creatures/ | Interactive legged-robot design; servo placement; generated printable connectors (Dynamixel) | GUI with off-the-shelf servo bodies as design objects |
| Computational Design of Robotic Devices from High-Level Motion Specifications | Ha et al. | T-RO 2018 | https://studios.disneyresearch.com/2018/07/03/computational-design-of-robotic-devices-from-high-level-motion-specifications/ (DOI 10.1109/TRO.2018.2830419) | Arrangement of a kit of off-the-shelf actuators + brackets from end-effector trajectories | Task spec -> design built from a catalog of real actuators |
| RoboGrammar | Zhao et al. | ACM TOG (SIGGRAPH Asia) 2020 | https://people.csail.mit.edu/jiex/papers/robogrammar/ (DOI 10.1145/3414685.3417831) | Graph-grammar topology search + MPC per terrain | Discrete structural search with fabricability-by-construction |
| An Integrated Design Pipeline for Tactile Sensing Robotic Manipulators | Zlokapa et al. | ICRA 2022 | https://arxiv.org/abs/2204.07149 | Interactive graph-grammar hand assembly, cage deformation, auto-generated knit tactile glove + print files | **Closest tool:** interactive hand design GUI that also produces the tactile interface |
| Enumeration, structural and dimensional synthesis of robotic hands | Tamimi et al. | arXiv 2018 (rev. 2020) | https://arxiv.org/abs/1812.06348 | Type synthesis for a task, solvability, dimensional synthesis; framed as a first step to a design tool | Task -> topology -> dimensions software pipeline |

(Also Task2Hand and Passive Grippers above ship as tools; House of Dextra releases its pipeline.)

## 3. Mechanism-type (type synthesis) choice for fingers and joints

| Title | Authors | Venue / year | URL | What they optimize | Closest overlap with our plan |
|---|---|---|---|---|---|
| Enumeration, structural and dimensional synthesis of robotic hands | Tamimi et al. | arXiv 2018 | https://arxiv.org/abs/1812.06348 | Enumerates hand topologies (graph/screw theory) for a task, then dimensions | Type + dimensional synthesis, but serial revolute chains only |
| Unified topology and joint types optimization of general planar linkage mechanisms | Kang & Kim | Struct. Multidisc. Optim. 2018 | https://link.springer.com/10.1007/s00158-017-1887-x | Gradient topology opt. choosing revolute vs prismatic joints and linkage topology | Joint *type* as a design variable (planar linkages; finger-rehab example in a companion paper) |
| Force analysis of minimal self-adaptive fingers using variations of four-bar linkages | Nassar & Birglen | Mechanical Sciences 2021 | https://ms.copernicus.org/articles/12/1037/2021/ | Compares and optimizes four four-bar finger variants (some with prismatic joint) | Comparing finger mechanism variants under one criterion |
| Generating Robot Hands from Human Demonstrations | Yi et al. | arXiv 2026 | https://arxiv.org/abs/2606.20549 | Generalist hand vs low-DoF task hands with spatial four-bar mimic joints | Switches joint realization per task |
| PLATO Hand [own work, self-citation] | Kang et al. | arXiv 2026 | https://arxiv.org/abs/2602.05156 | Five-bar finger link lengths optimized to reduce MA variation; fingernail-shaped contact | MA as an explicit linkage objective + contact-shaping fingertip |
| Contact-aided crossed four-bar fingers; RCJs; RCM joints **[cited in RSS]** | Bai et al. 2016/2018; Kim et al. 2016; Toshimitsu et al. 2023; Hsu et al. 2019; Khullar et al. 2021 | various | see refs.bib | Single joint architectures, each argued in isolation | Our candidate PIP types; none compares them in one search |

No paper found that compares crossed four-bar vs RCJ vs serial revolute (direct or remote drive) for a finger joint inside one optimization. Web searches for a head-to-head RCJ vs pin vs four-bar finger comparison returned only qualitative trade-off statements in individual hand papers.

## 4. Contact interface, pad, skin, tactile coverage as input or objective

| Title | Authors | Venue / year | URL | What they optimize | Closest overlap with our plan |
|---|---|---|---|---|---|
| Robot Finger with RCM Mechanism for Covering Joints with Thick Skin **[cited in RSS]** | Hsu et al. | IROS 2019 | see refs.bib | Joint mechanism chosen so thick skin covers the palmar joint | **Very close in motivation:** mechanism chosen for skin coverage (hand-designed, not optimized) |
| A Multi-Fingered Robot Hand with RCM Mechanisms for Covering Joints with Soft Skin **[cited in RSS]** | Khullar et al. | ROBIO 2021 | see refs.bib | Same, multi-finger | Same |
| Encircling Skin Structure for Covering the Palmar and Dorsal Side of Robot Hand Joints with Thick 3-Axis Tactile Sensors | Torii et al. | Humanoids 2023 | https://doi.org/10.1109/Humanoids57100.2023.10375145 | Skin wraps joints and phalanges; adaptive joints | Joint design for skin coverage across flexion |
| Sensorized Soft Skin for Dexterous Robotic Hands **[cited in RSS]** | Egli et al. | ICRA 2024 | https://arxiv.org/abs/2404.19448 | Pleated/origami skin that does not limit joint RoM | Skin vs RoM trade-off |
| Embedding high-resolution touch across robotic hands (F-TAC Hand) | Zhao et al. | Nature Mach. Intell. 2025 | https://arxiv.org/abs/2412.14482 (DOI 10.1038/s42256-025-01053-3) | Hand with vision-based tactile on ~70% of surface; sensor shells as structure | Coverage as headline metric (hand-designed) |
| GelSight Svelte **[cited in RSS]** | Zhao & Adelson | IROS 2023 | https://arxiv.org/abs/2309.10885 | Finger-length sensing coverage | Coverage of finger surface |
| Data-Driven Optimization of Tactile Sensor Configurations for Efficient Dexterous Manipulation | Guo et al. | arXiv 2024 | https://arxiv.org/abs/2409.20473 | Prunes tactile sensor layout (92 -> 21) by task-performance importance | Sensor placement optimized for task, but on a fixed hand |
| The Role of Touch: Towards Optimal Tactile Sensing Distribution in Anthropomorphic Hands | Almeida et al. | ICNSC 2025 | https://arxiv.org/abs/2509.14984 | Which hand regions need tactile sensing for in-hand reorientation (RL ablation) | Pad-centric vs tip-centric contact relevance per task |
| A Modularized Design Approach for GelSight Family of Vision-based Tactile Sensors | Agarwal et al. | IJRR (accepted) 2025 | https://arxiv.org/abs/2504.14739 | Optical design of tactile sensors from user CAD via simulation objectives | Sensor geometry as optimization input from CAD |
| Function-based Parametric Co-Design of Dexterous Hands | Mirzaee et al. | arXiv 2026 | https://arxiv.org/abs/2604.27557 | Fingertip surface-curvature kernels as design variables | Contact surface as design variable (but not as a given mesh to be carried) |
| LUMO: Designing Luminous Contact Morphology for Whole-Finger Contact Observation [own work, self-citation] | Kang et al. | arXiv 2026 | https://arxiv.org/abs/2609.18165 | Finger contact morphology co-designed with optical response | Whole-finger contact interface as a design object |
| An Integrated Design Pipeline for Tactile Sensing Robotic Manipulators | Zlokapa et al. | ICRA 2022 | https://arxiv.org/abs/2204.07149 | Generates a knit tactile glove to fit the designed hand | Interface generated *from* the hand (our direction is the reverse: hand from interface) |

## 5. Actuator selection and packaging in the loop

| Title | Authors | Venue / year | URL | What they optimize | Closest overlap with our plan |
|---|---|---|---|---|---|
| Interactive Design of 3D-Printable Robotic Creatures | Megaro et al. | SIGGRAPH Asia 2015 | (see §2) | Servo placement as user-editable objects; auto-generated connectors | Servo bodies inside the design geometry |
| Computational Design of Robotic Devices from High-Level Motion Specifications | Ha et al. | T-RO 2018 | (see §2) | Search over arrangements of off-the-shelf actuator modules | Discrete actuator catalog in the design loop |
| Application-Oriented Co-Design of Motors and Motions for a 6DOF Robot Manipulator | Stein et al. | arXiv 2023 (MERL) | https://arxiv.org/abs/2310.03132 | Motor geometry co-designed with trajectories | Actuator sizing vs task torque (arm, not hand) |
| PACT: Posture-Aligned Co-Design Technique | Sasazaki et al. | arXiv 2026 | https://arxiv.org/abs/2610.18443 | Servo interference/assembly clearance constraints; matched torque caps vs LEAP | **Closest for hands:** servo packaging constraints in finger link optimization |
| PACT: Pose-Robust Actuation Co-Design for Tendon-Driven Robotic Hands | Kumar et al. | arXiv 2026 | https://arxiv.org/abs/2611.05302 | Tendon routing, moment arms, capstans under actuator limits and bandwidth; compares two QDD actuators | Force floor across poses + actuator comparison (tendon, not linkage) |
| House of Dextra | Fay et al. | ICLR 2026 | (see §1) | Designs restricted to accessible components | Fabricability from catalog parts |

## Gap

What is already done, and by whom:

- **Task spec -> finger/hand design:** done many times (Hazard 2018, Pan 2021, DiffHand 2021, Task2Morph 2023, House of Dextra 2026, Mirzaee 2026, Yi 2026, Task2Hand 2026). Task specs are usually object sets, trajectories, demonstrations or RL rewards, not a compact (flexion range, fingertip force, contact location) spec. Our Drake tasks are evaluation, not inner-loop reward, which makes us cheaper but less "co-design" than most of these.
- **Interface mesh as input:** not found. Mesh inputs in prior work are the *object* (Fit2Form, Passive Grippers, DGDM). Zlokapa 2022 goes the other way: it generates the tactile glove from the designed hand. Mirzaee 2026 and Structural Affinity 2026 optimize the contact surface shape itself. Nobody takes a given pad/skin/sensor mesh as a fixed part the mechanism must carry and expose.
- **Mechanism-type choice:** type synthesis exists for serial chains (Tamimi 2018) and planar R/P joints (Kang & Kim 2018); Yi 2026 switches to four-bar mimic joints for low-DoF task hands. Not found: a search that chooses among crossed four-bar, RCJ, direct-drive revolute and remote-drive revolute for a finger joint.
- **Actuator choice:** catalog actuators in the loop exist outside hands (Ha 2018, Megaro 2015). For hands, PACT (Sasazaki 2026) imposes servo interference constraints and the tendon PACT (Kumar 2026) compares two actuators. Neither makes the servo model (body size vs torque) a discrete design variable traded against coverage.
- **Coverage objective:** coverage is a headline hardware metric (F-TAC, Svelte, Torii 2023) and the explicit motivation of RCM fingers (Hsu 2019, Khullar 2021, already cited). Sensor *placement* is optimized on fixed hands (Guo 2024, Almeida 2025). Not found: palmar pad coverage across flexion used as an optimization objective over mechanism type and dimensions.
- **GUI:** interactive design tools exist (LinkEdit, linkage characters, Megaro, Zlokapa 2022). Zlokapa 2022 is the closest: interactive hand design + tactile interface + fabrication. Task2Hand 2026 is a newer agent-based "tool" with collision gates and human-in-the-loop.

**Honest verdict:** No single piece of our plan is new in isolation: task-driven finger design, type synthesis, actuator packaging constraints, coverage-motivated joint design and design GUIs all have precedents. The new combination is: (a) a *given* contact-interface mesh as a fixed input, (b) a discrete choice among four concrete PIP joint realizations (crossed four-bar, RCJ, 2R-DD, 2R-remote), (c) with servo model as a discrete variable whose body enters packaging and collision checks, (d) optimizing pad coverage across flexion under an MA floor, with idealized (actuator-free) upper bounds. The works to watch most closely are Hsu 2019 / Khullar 2021 (same motivation, already cited), Zlokapa 2022 (same tool shape), Mirzaee 2026 and Yi 2026 (recent, broad parametric hand design), and Sasazaki 2026 PACT (servo packaging in hand optimization, submitted to ICRA 2027, so a likely reviewer reference).

## Top 5 must-read

1. **Zlokapa et al., ICRA 2022 (arXiv 2204.07149).** Closest *tool*: interactive GUI hand design that integrates the tactile interface and outputs fabrication files. Reviewers will ask how ours differs: we take the interface as given and choose mechanism type to expose it; they design the hand and wrap a glove around it.
2. **Hsu et al., IROS 2019 + Khullar et al., ROBIO 2021 [cited in RSS].** Same motivation (choose the joint mechanism so skin covers the joint). We must frame ours as the systematic, optimized, multi-type generalization.
3. **Mirzaee, Gupta, Yuan, arXiv 2026 (2604.27557).** Broadest recent parametric hand co-design including contact-surface geometry; likely to be cited as "already does function-based hand design". It has no mechanism-type choice and no actuator model.
4. **Yi et al., arXiv 2026 (2606.20549), with House of Dextra (ICLR 2026).** Task-specific hands that switch joint realization (four-bar mimic joints) and fabricate quickly. Closest to "mechanism type depends on task".
5. **Sasazaki et al., PACT, arXiv 2026 (2610.18443).** Servo interference and assembly constraints in hand link optimization, under matched torque caps. Closest to our actuator-packaging constraint and likely in the same review pool (ICRA 2027).

Honourable mention: Tamimi et al. 2018 (type synthesis for hands framed as a design tool) and Task2Hand 2026 (agentic task-brief-to-hand pipeline with collision gates).
