# Survey: compliant structures that bridge the palmar MCP / PIP gaps

Scope: 2-DoF finger (MCP + crossed four-bar PIP) with rigid-backed pads on the proximal and distal phalanges. Two palmar gaps (palm to proximal pad at the MCP; proximal pad to distal pad at the PIP) change length during flexion, and the four-bar adds relative sliding between pads. We look for structures that bridge each gap continuously, add little joint torque, do not buckle into the object, and can carry sensing.

Verification: every entry was found by web search and checked against arXiv, a publisher or repository page, or Crossref (DOI resolved to the listed title). Notes marked "(abstract)" come from the abstract or landing page only. Notes marked "(full text)" come from the paper body.

Survey date: 2026-12-09.

---

## 1. Continuous skins and coverings over robot or prosthetic hand joints

| # | Title | Authors | Venue / year | URL | Structure and how it handles flexion | Relevance to our gaps |
|---|---|---|---|---|---|---|
| 1.1 | Sensorized Soft Skin for Dexterous Robotic Hands | Egli, Forrai, Buchner, ..., Katzschmann | ICRA 2024 | https://arxiv.org/abs/2404.19448 (DOI 10.1109/ICRA57147.2024.10611404) | 1 mm cast silicone skin over the Faive hand, which has rolling-contact joints. Each joint gets stacked hexagonal origami layers (MCP 6 layers, rotated 30 deg per layer; PIP and DIP 4 layers). The palmar side is pleated, and the palmar phalanx sections are thickened so the skin does not buckle into the joint. ROM loss is up to about 10 deg, and the skin pulls the finger toward extension. Holding force rose about 4x on LDPE and about 2x on rubber surfaces. (full text) | The closest precedent. It shows a palmar pleat over a joint that both rolls and slides, it is sensorized (piezoresistive), and it reports the torque/ROM cost. |
| 1.2 | Anthropomorphic finger for grasping applications: 3D printed endoskeleton in a soft skin | Tavakoli, Sayuk, Lourenço, Neto | Int. J. Adv. Manuf. Technol. 91, 2017 | https://doi.org/10.1007/s00170-016-9971-8 (arXiv 2304.06517) | A rigid printed flexure endoskeleton with a resin skin cast in one piece. The skin shape at the joint is adapted to avoid silicone buckling, which otherwise blocks full flexion. (abstract + search excerpt) | Shows that a monolithic cast skin buckles at the palmar fold unless its geometry is relieved. |
| 1.3 | A practical 3D-printed soft robotic prosthetic hand with multi-articulating capabilities (X-Limb) | Mohammadi, Lavranos, Zhou, ..., Oetomo | PLOS ONE 15(5), 2020 | https://doi.org/10.1371/journal.pone.0232766 | Monolithic printed hand with membrane-enclosed flexure joints. The membrane spans the joint and is printed together with the finger. (abstract) | A single TPU print can close the gap, but Egli et al. note that skin protrudes into the flexing region. |
| 1.4 | Development of a Five-Fingered Biomimetic Soft Robotic Hand by 3D Printing the Skin and Skeleton as One Unit | Miyama, Kawaharazuka, Okada, Inaba | IROS 2023 | https://arxiv.org/abs/2503.00789 (DOI 10.1109/IROS55552.2023.10341570) | Skin and skeleton printed together in 50A material. The skin is 0.5 mm at joints and 2 mm elsewhere. The palmar side has holes at the joints to prevent folding and breakage, and the dorsal side has exaggerated wrinkles. Peak flexion tendon tension was 52.7 N with both features and 87.8 N with neither. (full text) | A useful counterpoint: they open the palmar joint skin to save torque. This quantifies how much a continuous palmar bridge costs. |
| 1.5 | GelSight EndoFlex: A Soft Endoskeleton Hand with Continuous High-Resolution Tactile Sensing | Liu, Zamora Yañez, Adelson | RoboSoft 2023 | https://arxiv.org/abs/2303.17935 (DOI 10.1109/RoboSoft55895.2023.10122053) | Flexure endoskeleton cast in silicone. Creases at the joints reduce squashing, and curved hinges reduce peeling. Two cameras per finger with overlapping views give continuous sensing along the finger. (abstract + press) | A creased silicone joint that is also a continuous optical tactile surface. |
| 1.6 | A Passively Bendable, Compliant Tactile Palm with RObotic Modular Endoskeleton Optical (ROMEO) Fingers | Liu, Adelson | ICRA 2024 | https://arxiv.org/abs/2404.08227 | Structurally compliant palm and fingers with optical sensing. The palm deforms to increase contact area. (abstract) | Covers the palm side of the MCP gap. Palm compliance is an alternative to bridging. |
| 1.7 | Leap Hand V2 Advanced: Dexterous, Low-Cost Hybrid Rigid-Soft Hand for Robot Learning | Shaw et al. | Humanoids 2025 | https://doi.org/10.1109/HUMANOIDS65713.2025.11203038 | Hybrid rigid-soft hand: a 3D-printed flexible outer skin over a rigid inner bone frame (as described in the related arXiv 2411.13677). (metadata + related paper) | Shows TPU-printed outer skins over rigid bones in a low-cost hand. The joint-gap treatment is not detailed. |
| 1.8 | Comparison of mechanical properties of silicone and PVC cosmetic gloves for articulating hand prostheses | Smit, Plettenburg | J. Rehabil. Res. Dev. 50, 2013 | https://doi.org/10.1682/JRRD.2011.12.0238 | Six cosmetic gloves tested on joint flexion. Silicone gloves had lower joint stiffness and lower peak torque than PVC. (abstract) | Gives baseline numbers for the torque a full-coverage elastomer glove adds at finger joints. |
| 1.9 | A mechanism to compensate undesired stiffness in joints of prosthetic hands | Smit, Plettenburg, van der Helm | Prosthet. Orthot. Int., 2014 | https://doi.org/10.1177/0309364613488620 | A negative-stiffness element in the finger cancels glove stiffness. It cut required input torque by 58% (PVC) and 52% (silicone). (abstract via search) | If a bridge adds torque, it can be cancelled passively. Relevant to the servo torque budget. |

## 2. Compliant joint-bridging structures (bellows, origami/kirigami, scales, textiles, auxetics, fluid)

| # | Title | Authors | Venue / year | URL | Structure and how it handles flexion | Relevance to our gaps |
|---|---|---|---|---|---|---|
| 2.1 | Kirigami skins make a simple soft actuator crawl | Rafsanjani, Zhang, Liu, Rubinstein, Bertoldi | Science Robotics 3(15), 2018 | https://doi.org/10.1126/scirobotics.aar7555 | A kirigami sheet wrapped on an extending actuator. When stretched, the cuts buckle out of plane into scale-like texture with anisotropic friction. (abstract) | Kirigami gives large stretch at low stiffness, but the pop-out is outward. On a palmar bridge this is texture against the object, which can be good for friction and bad for smoothness. |
| 2.2 | Pneumatic Soft Actuators With Kirigami Skins | Khosravi, Iannucci, Li | Front. Robot. AI 8, 2021 | https://doi.org/10.3389/frobt.2021.749051 | A kirigami skin over a balloon. The cut pattern programs twist and extension. Stretchability comes from out-of-plane buckling at the slits. (abstract) | Cut pattern sets stretch per unit length, so the bridge strain can be matched to the gap length change. |
| 2.3 | Robotic skins inspired by auxetic metamaterials for programmable bending of soft actuators | Pu et al. | Materials & Design, 2024 | https://doi.org/10.1016/j.matdes.2024.113334 | An auxetic metamaterial sleeve. The unit-cell count tunes bending curvature and cross-section. (abstract) | Auxetic lattices expand laterally when stretched rather than necking, so the bridge stays wide while extending. Printable in TPU. |
| 2.4 | Fish-inspired flexible protective material systems with anisotropic bending stiffness | Zolotovsky et al. | Communications Materials 2, 2021 | https://doi.org/10.1038/s43246-021-00140-3 | Bichir-scale prototypes. Peg-and-socket joints resist bending along one axis, and sliding-overlap joints let columns of scales slide apart freely along the other. (abstract) | A model for overlapping rigid scales over the PIP gap: free sliding in flexion, a closed surface, and anisotropic stiffness. |
| 2.5 | Bio-Inspired Protective Skin Mechanism with an Exhaustive Arrangement of Tiny Rigid Bodies | Tadakuma, Tetsui, Shimizu et al. | AMAM 2023 (extended abstract) | https://doi.org/10.18910/92324 | Small overlapping rigid plates with no gaps, joined by elastic wire, as a flexible puncture-resistant skin for soft robots. (repository page) | Rigid overlapping plates keep a closed surface while the underlying length changes, which avoids pinching. |
| 2.6 | RobotSweater: Scalable, Generalizable, and Customizable Machine-Knitted Tactile Skins for Robots | Si et al. | arXiv 2023 (ICRA 2023) | https://arxiv.org/abs/2303.02858 | Machine-knitted conductive-yarn tactile skin that conforms to curved robot surfaces. (abstract) | Knit stretches a lot at low force and is sensorized by construction. The sheet is thick for a finger gap. |
| 2.7 | CushSense: Soft, Stretchable, and Comfortable Tactile-Sensing Skin for Physical Human-Robot Interaction | Xu et al. | ICRA 2024 | https://arxiv.org/abs/2405.03155 | Fabric-based stretchable capacitive skin for whole-arm coverage, including across configuration changes. (abstract + search excerpt) | Shows that stretchable fabric capacitive skin works across joints. Scale-down to finger size is unproven. |
| 2.8 | Design of a Five-Fingered Hand with Full-Fingered Tactile Sensors Using Conductive Filaments and Its Application to Bending after Insertion Motion | Miyama et al. | Humanoids 2022 | https://arxiv.org/abs/2412.00732 (DOI 10.1109/HUMANOIDS53995.2022.10000181) | A flexible epidermis with a conductive-filament "nerve" line. Contact position along the whole finger, joints included, comes from resistance change. (abstract) | A cheap way to sensorize a printed bridge: one filament line through the bridge. |
| 2.9 | Compliant tactile sensor with fluid-filled, sponge-like material | (SynTouch patent) | US 9,080,918 B2 | https://patents.google.com/patent/US9080918B2 | A fluid-filled porous core under an elastomer skin. It extends the BioTac principle (liquid-inflated skin over a rigid core, sensed by pressure). (patent) | A fluid pouch bridge would redistribute volume as the gap changes and could be sensed by a single pressure transducer. Included as a principle, not as a peer-reviewed reference. |

## 3. Tactile skins that cover joints or the full hand

| # | Title | Authors | Venue / year | URL | Structure and how it handles flexion | Relevance to our gaps |
|---|---|---|---|---|---|---|
| 3.1 | Encircling Skin Structure for Covering the Palmar and Dorsal Side of Robot Hand Joints with Thick 3-Axis Tactile Sensors | Torii, Funabashi, Schmitz, Sugano | Humanoids 2023 | https://doi.org/10.1109/Humanoids57100.2023.10375145 | A uSkin (3-axis magnetic) skin that encircles the joint and adjacent phalanges. Adaptive joints keep sensing continuous on both the palmar and dorsal sides across the joint. (abstract) | The only work found that targets palmar joint sensing directly with thick rigid-backed sensors, which matches our rigid-backed pads. Must-read. |
| 3.2 | Stretchable capacitive tactile skin on humanoid robot fingers: first experiments and results | Gerratt, Sommer, Lacour, Billard | Humanoids 2014 | https://doi.org/10.1109/HUMANOIDS.2014.7041366 | Stretchable elastomer capacitive skin on a glove over the iCub finger. It tolerates more than 15% strain and senses above 250 kPa. Placed on the dorsal side, where joints stretch the skin. (abstract) | Shows that capacitive e-skin survives joint-level strain. Sizes the strain budget for a sensorized bridge. |
| 3.3 | Embedding high-resolution touch across robotic hands enables adaptive human-like grasping (F-TAC Hand) | Zhao et al. | Nature Machine Intelligence, 2025 | https://doi.org/10.1038/s42256-025-01053-3 (arXiv 2412.14482) | Vision-based tactile modules shaped to each phalanx and the palm, covering about 70% of the palmar surface. The paper does not discuss the joint gaps. (full text check) | State of the art in coverage. The remaining roughly 30% is largely the joint regions, which is our problem. |
| 3.4 | Self-supervised perception for tactile skin covered dexterous hands (Sparsh-skin) | Sharma et al. | arXiv 2025 | https://arxiv.org/abs/2505.11420 | Xela uSkin modules on the fingertips, phalanges, and palm of an Allegro hand. (abstract) | Typical phalanx-only coverage with gaps at the joints. A baseline layout. |
| 3.5 | SoTa: Soft Tactile Skins for Dexterous Manipulation | Yang, ..., Bao, Bohg | arXiv 2026 | https://arxiv.org/abs/2610.02338 | Low-cost capacitive skin with full-hand coverage (202 taxels). Traces survive 1,280 tight-fist folding cycles. (abstract) | The newest full-hand skin. The fold-durability figure is a useful target for a bridge flex circuit. |
| 3.6 | GelSight Svelte: A Human Finger-shaped Single-camera Tactile Robot Finger with Large Sensing Coverage and Proprioceptive Sensing | Zhao, Adelson | arXiv 2023 | https://arxiv.org/abs/2309.10885 | A single curved-mirror camera covers the full 83.5 mm finger length. The finger is not jointed. (abstract) | Shows the value of uninterrupted length-wise sensing. It avoids rather than solves the joint problem. |

## 4. Evidence that palmar continuity and compliance help grasping

| # | Title | Authors | Venue / year | URL | Finding | Relevance to our gaps |
|---|---|---|---|---|---|---|
| 4.1 | Sensorized Soft Skin for Dexterous Robotic Hands | Egli et al. | ICRA 2024 | https://arxiv.org/abs/2404.19448 | Continuous skin (joints included) gave about 4x holding force on LDPE and about 2x on rubber surfaces. No gain on sandpaper. (full text) | The cleanest quantitative evidence that continuous palmar skin improves power grasp. It does not isolate the joint portion. |
| 4.2 | Controlling Palm-Object Interactions via Friction for Enhanced In-Hand Manipulation | Teeple, Aktaş, Yuen, Kim, Howe, Wood | IEEE RA-L, 2022 | https://doi.org/10.1109/LRA.2022.3143578 | Palm friction and preload change grasp stability and the available manipulation primitives. (full text, p. 1) | The MCP gap is where the palm meets the finger. Friction there matters for palm-involved grasps. |
| 4.3 | A Passively Bendable, Compliant Tactile Palm with ROMEO Fingers | Liu, Adelson | ICRA 2024 | https://arxiv.org/abs/2404.08227 | A compliant palm increases contact area with objects pressed into it. (abstract) | Supports compliant coverage at the palm-finger junction. |
| 4.4 | Embedding high-resolution touch across robotic hands (F-TAC) | Zhao et al. | Nat. Mach. Intell. 2025 | https://doi.org/10.1038/s42256-025-01053-3 | Across 600 trials, full-hand tactile feedback beat non-tactile alternatives in multi-object grasping (p < 0.0001). (abstract) | Coverage, not only fingertips, has functional value. |
| 4.5 | Human hand anatomy: flexion creases as skin "joints" | (anatomy reference, Univ. of Oklahoma HSC teaching page) | n.d. | https://ouhsc.edu/bserdac/dthompso/web/namics/hand.htm | Palmar skin is thick and tethered to deep fascia at the flexion creases. Creases anchor the skin during grasp and let it fold without bunching. (web page) | Biological design rule: the human palmar bridge is anchored at the creases and folds inward, which is the opposite of a free bellows. Teaching material, not primary research. |

## 5. Design methods: skin strain, length change, and bridge shape optimization

| # | Title | Authors | Venue / year | URL | Method | Relevance to our gaps |
|---|---|---|---|---|---|---|
| 5.1 | Dynamic Understanding of Human-Skin Movement and Strain-Field Analysis | Wessendorf, Newman | IEEE TBME 59(12), 2012 | https://doi.org/10.1109/TBME.2012.2215859 | Motion-capture marker grid gives a skin strain field over a joint (knee) and the lines of non-extension, minimum extension, and minimum compression. (abstract) | The same analysis applied to the simulated surface between pad edges gives, for our MCP and PIP gaps, the stretch and the directions in which the bridge sees no strain. Those directions are where to put inextensible ribs or sensor traces. |
| 5.2 | Rapid Design and Fabrication of Body Conformable Surfaces with Kirigami Cutting and Machine Learning | Bali, Li, Chen, Li | Advanced Science, 2026 (arXiv 2511.13941) | https://arxiv.org/abs/2511.13941 (DOI 10.1002/advs.202522787) | Skin strain and Poisson's ratio come from 3D scans at two joint angles. A GP surrogate of FEA maps cut lengths to strain, and CMA-ES inverse-designs the kirigami patch. (abstract) | A directly transferable pipeline: our CAD gives the gap boundary at q = 0 and q_max, so the required strain field is known exactly and kirigami cuts can be inverse-designed. |
| 5.3 | Anthropomorphic finger ... 3D printed endoskeleton in a soft skin | Tavakoli et al. | IJAMT 2017 | https://doi.org/10.1007/s00170-016-9971-8 | Nonlinear large-deformation FEA of the flexure and skin for flexion, lateral deflection, and stress concentration. (search excerpt) | An FEA check of bridge buckling direction and torque before printing. |
| 5.4 | Development of a Five-Fingered ... Skin and Skeleton as One Unit | Miyama et al. | IROS 2023 | https://arxiv.org/abs/2503.00789 | An ablation of joint-skin features (hole/no hole x wrinkle/no wrinkle) with tendon-tension measurement. (full text) | A simple experimental protocol to copy for measuring the bridge's added torque. |

---

## Design options for our gaps

Our constraints: (a) the gap length changes with flexion, and at the PIP the crossed four-bar also makes the distal pad slide relative to the proximal pad; (b) servo torque is limited; (c) the bridge must not bulge or buckle into the object (outward is the palmar side); (d) we 3D-print the skeleton and can cast silicone or print TPU; (e) sensing is a bonus.

The key quantity is the gap boundary curve L_gap(q): the palmar arc length between pad edges at each joint angle. Our kinematics give it exactly (Section 5). Each family below differs in how it absorbs ΔL = L_gap(q) − L_gap(0) and the shear from four-bar sliding.

### A. Pleated or folded elastomer bridge with inward-folding guidance (Egli et al. style)
- **What:** A thin (0.5 to 1 mm) cast silicone or printed TPU membrane spanning pad edge to pad edge, with one or more pleats (origami folds) whose fold lines are pre-biased inward. Thick, stiff edge bands are bonded to the pad backs, as in Egli's thickened palmar sections.
- **Torque:** Low to moderate. Egli et al. report a measurable pull toward extension and up to about 10 deg ROM loss, and Miyama et al. show that a plain continuous membrane costs about 1.7x the tendon tension.
- **Buckling into object:** This is the main risk. On flexion the palmar gap shortens, so the material must go somewhere. Inward-biased pleats (and creases anchored to the skeleton, like human flexion creases [4.5]) keep it from bulging out.
- **Sliding pads:** Pleats absorb axial change well. Four-bar shear needs a pleat that also tolerates in-plane shear (Egli's hexagonal origami handles combined motions).
- **Manufacturing:** Easy. A two-part printed mould and silicone cast, or direct TPU print (Mohammadi [1.3], Miyama [1.4]).
- **Sensing:** Piezoresistive inserts (Egli) or a conductive filament line (Miyama [2.8]).
- **Refs:** 1.1, 1.2, 1.4, 1.5, 2.8.

### B. Overlapping rigid scales or shingles that slide (fish-scale / armor family)
- **What:** Two to four thin rigid or semi-rigid plates (printed, possibly with a silicone or tactile facing), each hinged or flexure-attached to one pad edge and lapping over the next. Flexion slides them over each other, so length change is absorbed by overlap, not strain.
- **Torque:** Near zero apart from friction and the return spring, because no material is stretched.
- **Buckling into object:** None in the classic sense, since the plates are rigid. The risks are edge snagging and scales lifting. Bevelled edges and a light elastic return wire help (Tadakuma [2.5]).
- **Sliding pads:** The best of all families. Sliding-overlap joints are made for relative translation (Zolotovsky [2.4]), so the four-bar slide is native.
- **Manufacturing:** Easy (print). Small parts need careful tolerancing.
- **Sensing:** Each scale can carry a small rigid-backed taxel (uSkin-like, Torii [3.1]) with the same pad-sensor technology. Only the overlap seam is unsensed.
- **Refs:** 2.4, 2.5, 3.1.

### C. Kirigami or auxetic stretch sheet, inverse-designed to the gap strain
- **What:** A TPU or silicone sheet with a cut pattern (kirigami) or auxetic lattice whose local stiffness and Poisson's ratio follow the computed gap strain field (Bali et al. [5.2] pipeline).
- **Torque:** Low. Kirigami stretches at very low force before stiffening, with a J-curve.
- **Buckling into object:** Kirigami pops out of plane on stretch (Rafsanjani [2.1]). That happens on extension, when the palmar gap is longest, and gives grip texture. Under compression (flexion) the sheet must fold. Auxetic lattices [2.3] avoid necking and keep width.
- **Sliding pads:** Shear can be programmed into the cut pattern (Khosravi [2.2]: twist and extension coupling).
- **Manufacturing:** Laser-cut sheet or direct print, both easy.
- **Sensing:** Harder, because cuts interrupt traces. Run traces along the lines of non-extension [5.1].
- **Refs:** 2.1, 2.2, 2.3, 5.1, 5.2.

### D. Encircling or wrapped tactile skin across the joint (Torii et al.)
- **What:** Extend the pad sensor skin around the joint itself, with the sensor array mounted on a skin that wraps the joint, so sensing is continuous palmar and dorsal.
- **Torque:** Depends on wrap thickness. Thick 3-axis sensors need joint redesign (adaptive joints in [3.1]).
- **Buckling into object:** Moderate. A thick skin over a shrinking palmar gap must compress.
- **Sliding pads:** Poor without redesign. The wrap assumes a pure revolute joint.
- **Manufacturing:** Moderate to hard.
- **Sensing:** Native.
- **Refs:** 3.1, 3.2, 3.5.

### E. Fluid- or gel-filled pouch bridge
- **What:** A sealed elastomer pouch (liquid or gel) spanning the gap. Volume is conserved, so when the gap shortens the pouch thickens rather than folds, and contact pressure is read by one transducer (BioTac principle [2.9]).
- **Torque:** Low if the pouch is under-filled.
- **Buckling into object:** It bulges outward on flexion, which here means into the object. That can act as a deliberate soft cushion, but it changes contact geometry.
- **Sliding pads:** Good, since fluid takes shear.
- **Manufacturing:** Moderate (sealing, leaks).
- **Sensing:** A single pressure reading is easy. Spatial resolution is poor.
- **Refs:** 2.9.

### F. Textile or knit bridge
- **What:** A pre-tensioned stretch fabric or knit band spanning the gap, optionally knitted with conductive yarn (RobotSweater [2.6], CushSense [2.7]).
- **Torque:** Very low.
- **Buckling into object:** Pre-tension keeps it taut at every angle if it is tensioned at the shortest gap. It then stretches as the gap lengthens.
- **Sliding pads:** Good.
- **Manufacturing:** Off-the-shelf fabric, glued or clamped to the pad edges. Durability and wear on the palmar side are concerns.
- **Sensing:** Possible (knit capacitive). Hard at about 10 mm scale.
- **Refs:** 1.8 (glove torque baselines), 2.6, 2.7.

---

## Top 5 must-read

1. **Egli et al., Sensorized Soft Skin for Dexterous Robotic Hands (ICRA 2024).** The closest system: a palmar pleated plus origami skin over rolling-contact joints, sensorized, with measured ROM cost and about 2 to 4x grasp holding force. It is the template for option A and the benchmark to beat.
2. **Torii, Funabashi, Schmitz, Sugano, Encircling Skin Structure ... Robot Hand Joints with Thick 3-Axis Tactile Sensors (Humanoids 2023).** The only paper found that explicitly targets sensing at the joint with thick rigid-backed sensors, the same kind of pads we have.
3. **Miyama et al., Five-Fingered Biomimetic Soft Robotic Hand ... Skin and Skeleton as One Unit (IROS 2023).** A quantitative ablation: palmar joint holes and dorsal wrinkles cut flexion tension from 87.8 N to 52.7 N. It sizes the torque penalty of a naive continuous palmar membrane and gives a test protocol.
4. **Zolotovsky et al., Fish-inspired flexible protective material systems with anisotropic bending stiffness (Commun. Mater. 2021).** The mechanics of sliding-overlap scale joints. It is the basis for option B, the family most compatible with four-bar pad sliding.
5. **Bali et al., Body Conformable Surfaces with Kirigami Cutting and Machine Learning (Adv. Sci. 2026 / arXiv 2511.13941), read with Wessendorf & Newman (TBME 2012).** Together they give the design method: compute the strain field between two joint angles, then inverse-design the bridge. With our exact kinematics this is a clean, publishable design step.

## Gaps noticed

- No peer-reviewed description was found of how commercial hands (Shadow, Psyonic, Tesla Optimus, Allegro covers) bridge palmar joint gaps. These were deliberately not cited.
- No paper isolates the grasp benefit of covering only the inter-phalangeal gaps, as opposed to the whole skin. This is an open contribution.
- No work found addresses a bridge over a crossed four-bar joint, where the pads slide relative to each other. Rolling-contact joints (Faive, 1.1) are the nearest case.
