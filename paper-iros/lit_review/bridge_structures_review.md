# Review: structures for a single-piece TPU bridge across the PIP joint

Companion to `compliant_gap_bridge_survey.md` (same folder). That survey's verified entries are reused by number (for example [S1.1] = Egli et al.) and not repeated. This review adds the aerospace fairing / morphing-skin literature, joint-covering mechanisms, flexure and fold principles, and TPU material data, and judges every principle against the prescribed PIP motion.

Survey date: 2026-12-09. Bibliographic data for every new entry was checked against Crossref (DOI resolves to the listed title, authors, venue). Depth of reading is marked per entry: **(full text)**, **(partial full text)**, **(abstract)**, or **(secondary)** when a detail comes only from a related paper, a thesis synopsis, or a search snippet. Anything we could not confirm is marked **UNVERIFIED**.

## 0. The motion the bridge must accommodate (from our kinematics)

In the proximal-pad frame, the distal pad rotates by q = 0 to about 150 deg (palmar flexion).

- Face-level corners: 21.7 mm apart at q = 0, 0.9 mm at q = 120 deg (about 96% shortening of the chord).
- Mount-level corners (4 mm deeper): at least 7.3 mm apart at all q.
- An inextensible arc tangent to both pad faces misses the motion by up to 17 mm, so bending alone cannot accommodate it. The bridge has to fold.
- Free room between the pad ends shrinks from 87 to 8 mm² per unit width. The fold therefore has to retreat dorsally into the joint, between the two 8 mm pin housings.

Two quick checks (our arithmetic, not from the literature) set the scale:

1. **Volume.** A membrane of thickness t spanning the 21.7 mm face chord holds about 21.7·t mm² of material per unit width. At t = 0.4 mm (one 0.4 mm extrusion width) that is 8.7 mm², which is already more than the 8 mm² left between the pad ends at q = 120 deg. Even a single-extrusion membrane cannot stay between the pad ends. Most of its length must leave that region, dorsally.
2. **Fold strain.** A 180 deg fold of a strip of thickness t around an inner radius r has a peak surface bending strain of about ε ≈ t / (2r + t). To keep ε ≤ 10% (the range in which printed TPU behaves linearly, see Section 4) at t = 0.4 mm needs r ≥ 1.8 mm. At t = 0.8 mm it needs r ≥ 3.6 mm. The fold radius competes for the same dorsal room as the fold length, so the hinge lines should be locally thin even if the plates between them are thicker.

So the requirement is a **compression-dominated, retracting fold**: a large length change (about 20.8 mm) has to disappear dorsally while the object-facing surface stays closed. Most morphing-skin literature is the opposite case, stretch with small strains. Section 2 uses this distinction to sort the literature.

---

## 1. Structures, one by one

Columns used in every entry:
- **Principle**: how the motion is accommodated.
- **Deformation space**: the room the structure needs to deform into.
- **Strain concentration**: where the peak strain sits.
- **Articulation resistance**: added joint torque.
- **Transverse (contact) resistance**: stiffness against an object pressing on the surface.
- **Surface continuity**.
- **Manufacturing**: complexity.
- **TPU single-material**: whether a single-material FDM TPU print can make it.

### 1.1 Compliant morphing fairing for hinged aerodynamic surfaces (Bristol, Woods group)

**[B1] Mahid, N. M., Woods, B. K. S.** "Initial exploration of a compliance-based morphing fairing concept for hinged aerodynamic surfaces." *Aerospace Science and Technology* 136, 108244, 2023. https://doi.org/10.1016/j.ast.2023.108244 (CC BY; Bristol record https://research-information.bris.ac.uk/en/publications/initial-exploration-of-a-compliance-based-morphing-fairing-concep). Authors: Mahid and Woods, not Friswell. **(abstract + repository page)** The full text was not reachable (publisher returned 403), so the structural diagrams were not inspected.

**[B2] Mahid, N. M., Schenk, M., Titurus, B., Woods, B. K. S.** "Parametric design studies of GATOR morphing fairings for folding wingtip joints." *Smart Materials and Structures* 34, 025049, 2025. https://doi.org/10.1088/1361-665X/adad21 **(partial full text)**

Related: Mahid, Schenk, Titurus, Woods, "Parametric Studies of Flexible Sandwich Panels As a Compliant Fairing for Folding Wingtip Joints," ASME SMASIS 2023, https://doi.org/10.1115/SMASIS2023-110481 (metadata only).

- **Principle:** The fairing is a continuous elastomeric skin (a GATOR sandwich panel, see 1.2) spanning a hinge between a fixed wing and a folding wingtip. The skin is carried on ribs. A central **pivoting rib** sits on the hinge and turns by half the fold angle, and optional **floating ribs** sit between it and the fixed parts. B1 reports that pivoting ribs beat fixed ribs on both skin strain and folding stiffness. The skin closes the gap by distributed stretch on the tension side and by compression on the other side.
- **Deformation space:** None outside the aerofoil envelope, since everything is designed to stay on the aerodynamic shape.
- **Strain concentration:** The skin on the **compression side buckles**. In B2 the top skin buckles at 20 to 30 deg of pivot-rib rotation (about a 40 to 60 deg fold). With no pre-strain the top skin is compressed from the start of folding. The paper states that "a pre-strain of at least 10% is required" to reach 20 deg before buckling. Two floating ribs suppress the buckling at any pre-strain.
- **Articulation resistance:** Every design variable affects torque. Thinner face sheets, longer chevrons, and larger chevron angles lower it. Pre-strain and floating ribs raise it. Absolute values are only in the figures.
- **Transverse resistance:** Provided by core thickness, the strongest lever against cross-section distortion under aerodynamic pressure.
- **Surface continuity:** Continuous until buckling. After buckling the cross-section is "severely distorted".
- **Manufacturing:** Multi-material FFF of two TPU grades (NinjaFlex face sheets, Armadillo core), plus ribs.
- **TPU single-material:** Two TPU hardnesses in the original. The face sheet alone is single-material TPU.
- **Lesson for us:** This is the closest aerospace analogue of our problem: one continuous surface over a hinge with smoothness required. The key negative finding transfers. **A surface that must shorten buckles early unless it is pre-stretched or supported by intermediate (floating) ribs.** Pre-strain cannot absorb our 96% shortening. Intermediate supports that turn at a fraction of q, the analogue of the pivoting and floating ribs, do transfer.

### 1.2 GATOR (Geometrically Anisotropic ThermOplastic Rubber) morphing skins

**[B3] Woods, B. K. S., Heeb, R. M.** "Design principles for geometrically anisotropic thermoplastic rubber morphing aircraft skins." *Journal of Intelligent Material Systems and Structures* 34(1), 29–46, 2023 (online 2022). https://doi.org/10.1177/1045389X221096155 (CC BY) **(full text)**

**[B4] Heeb, R. M., Dicker, M., Woods, B. K. S.** "Manufacturing and characterisation of 3D printed thermoplastic morphing skins." *Smart Materials and Structures* 31, 085007, 2022. https://doi.org/10.1088/1361-665X/ac71ed **(full text)**

- **Three principles (B3, quoted):** (1) "Use of thermoplastic elastomers that can be 3D printed into complex geometries"; (2) "Use of multiple nozzle 3D printers to combine different stiffnesses of material into a single component"; (3) "Exploitation of geometrical anisotropy and structural scaling laws to help decouple morphing skin design constraints."
- **Principle:** A thin, soft TPU face sheet (NinjaFlex 85A, 0.2 mm) is fused in-print to a stiff zero-Poisson chevron core (Armadillo 75D). In-plane stretch is taken by chevron bending. Out-of-plane stiffness comes from the core height, because EI grows roughly with the square of the distance of the core material from the neutral axis.
- **Deformation space:** In-plane only. The panel stays at its own thickness.
- **Strain concentration:** At the chevron bending members. For one MorphCore geometry, 30% global strain needs only about 1.5% material strain (B3). Face-sheet strain equals global strain.
- **Articulation resistance:** Low in-plane modulus. Panels cut axial rigidity by 50 to 80% at matched bending rigidity, compared with cores alone (B3).
- **Transverse resistance:** High. Three-point bending stiffness was about 2790 N/m for a 6 mm panel against 337 N/m for the 6 mm core alone. Going from a 3 to a 6 mm core gave a 727% rise in EI for 7.9% more mass (B4).
- **Surface continuity:** Continuous (closed panel).
- **Manufacturing:** Dual-nozzle FFF. Spans over 1 mm sagged and gaps over 6 mm bonded poorly. The soft-to-stiff TPU bond formed in situ with no adhesive (B4).
- **TPU single-material:** No. Two grades by design, although the geometric principle (core height for transverse stiffness, thin skin for compliance) also works in one grade.
- **Measured range:** Stretch ratio λ = 1.6 with linear core response. The skin softened above λ ≈ 1.1. One panel taken to λ = 1.8 kept 3.9% set. Failure began at λ = 2.75 (adhesive) and λ = 2.97 (bending members). (B4, full text)
- **Lesson for us:** Stretch-dominated. Useful only for the scaling rule (Principle 3) and the in-print bonding data. A face sheet in compression buckles (see B2).

### 1.3 Foldable, highly anisotropic morphing-skin unit cell (ETH, Ermanni group)

**[B5] Kölbl, M., Sakovsky, M., Ermanni, P.** "A highly anisotropic morphing skin unit cell with variable stiffness ligaments." *Composite Structures* 254, 112801, 2020. https://doi.org/10.1016/j.compstruct.2020.112801 (CC BY) **(abstract)** The full text was not reachable (403), so the structural diagrams were not inspected.

**[B6] Kölbl, M., Ermanni, P.** "Structural design and analysis of an anisotropic, bi-axially morphing skin concept." *Aerospace Science and Technology* 120, 107292, 2022. https://doi.org/10.1016/j.ast.2021.107292 (ETH copy: https://doi.org/10.3929/ethz-b-000522583) **(full text, intro and concept sections)**

- **Principle (B5, abstract):** An elastomer-free cell. Hinge-like CFRP ligaments "reversibly fold a supported mid-section in order to generate large in-plane displacements with low actuation forces, while preserving a smooth surface in both states." **This is a fold that removes surface length while keeping the outer face smooth, which is the closest match to our requirement among the morphing-skin papers.** B6 generalizes it to stacked, overlapping stiff platelets joined by meander ligaments. The platelets move rigidly and the ligaments bend. Small gaps and steps appear between platelets when the skin is stretched (B6).
- **Deformation space:** The mid-section folds out of the surface plane. From the abstract we cannot confirm which side it folds to (**UNVERIFIED**). The B6 platelets slide in-plane under overlapping neighbours.
- **Strain concentration:** In the ligaments (hinge lines). The platelets stay rigid.
- **Articulation resistance:** Low. In-plane actuation force is 1/3.64 of the out-of-plane load capacity (B5). B6 has an initial in-plane modulus of 198 kPa.
- **Transverse resistance:** High, by design. The folded section is **supported**, giving the 3.64 ratio (B5). The overlapping platelet stacks support each other (B6).
- **Surface continuity:** Smooth in both end states (B5). Small gaps and steps occur during motion (B6).
- **Manufacturing:** Multi-part composite layup (B5). B6 uses a polymer demonstrator with bonded platelet stacks. Both are complex.
- **TPU single-material:** The principle (stiff plates with thin hinge ligaments) can be printed in one TPU grade if the plates are thick and the hinge lines thin. The stiffness contrast then comes from geometry (t³ scaling), not from material.
- **Lesson for us:** A **supported, folding mid-section between two stiff plates** removes length without stretching anything, keeps the outer face smooth in both end states, and keeps transverse stiffness by supporting the fold. This is the template for our bridge.

### 1.4 Remote-centre-of-motion joints for joint-covering skins (Waseda, Sugano lab)

**[B7] Hsu, C., Schmitz, A., Kusayanagi, K., Sugano, S.** "Robot Finger with Remote Center of Motion Mechanism for Covering Joints with Thick Skin." *IEEE/RSJ IROS 2019*, pp. 3172–3178. https://doi.org/10.1109/IROS40897.2019.8968235 **(abstract + doctoral thesis synopsis, Waseda 2020: https://waseda.repo.nii.ac.jp/record/65760/files/Gaiyo-8810.pdf)**

**[B8] Khullar, G., Schmitz, A., Hsu, C., Sathe, P., Funabashi, S., Sugano, S.** "A Multi-Fingered Robot Hand with Remote Center of Motion Mechanisms for Covering Joints with Soft Skin." *IEEE ROBIO 2021*, pp. 564–570. https://doi.org/10.1109/ROBIO54168.2021.9739600 **(abstract)**

Related: Khullar, Hsu, Schmitz, Sugano, "A Self-Adaptive Underactuated Finger with RCM Mechanism ...," JSME ROBOMECH 2020, https://doi.org/10.1299/jsmermd.2020.2A1-J07 (metadata only). See also Torii et al. [S3.1].

- **Principle:** A 6-bar mechanism (two 4-bar parallelograms per virtual joint) moves the joint's centre of rotation **to the outer surface of the skin**. A non-stretchable 4 mm uSkin layer then covers the palmar side continuously, because the surface length at the joint does not change. "The position of the rotation point was adjusted to the desired skin thickness" (synopsis). Finger: about 90 mm long, 27 mm wide, 64 3-axis taxels.
- **Deformation space:** None for the skin. The mechanism needs room inside the finger for 4 thin bars, and the synopsis flags their stiffness as a weakness.
- **Strain concentration:** None in the skin (it is not stretched). Load concentrates in the thin bars.
- **Articulation resistance:** No skin-induced torque. Mechanism friction only.
- **Transverse resistance:** Full, since the skin is backed everywhere. The B8 abstract reports that "even thin objects that are grasped at the joints will make contact with soft skin". The synopsis claims no pinching.
- **Surface continuity:** Continuous at all angles (palmar side).
- **Manufacturing:** It moves the complexity into the linkage. The skin itself is simple.
- **TPU single-material:** Not applicable (this is a kinematic solution).
- **Lesson for us:** Pinch-free coverage is **a property of the joint kinematics**, not of the skin. Our crossed four-bar already brings the face corners to 0.9 mm at 120 deg, so near full flexion it nearly acts as a surface-level RCM. What it does not do is keep surface length constant at intermediate angles. The bridge's job is therefore not to bridge a large gap at full flexion but to **get out of the way** of two converging pad faces, while closing the 21.7 mm gap at extension.

### 1.5 Monolithic compliant rolling-contact joint (CRCJ)

**[B9] Zhang, D., Sun, Y., Lueth, T. C.** "Design of a novel tendon-driven manipulator structure based on monolithic compliant rolling-contact joint for minimally invasive surgery." *International Journal of Computer Assisted Radiology and Surgery* 16, 1615–1625, 2021. https://doi.org/10.1007/s11548-021-02442-w (open access, PMC8354933) **(full text)**

- **Principle:** Two cylindrical cams joined by four thin flexure straps in alternating sequence (a monolithic CORE/XR-type joint). The cams roll without slip, so the axis moves with the contact point. The joint is a single SLS PA2200 part.
- **Deformation space:** Only the strap thickness plus an intentional 0.8 mm gap. The straps wrap onto the cam surfaces.
- **Strain concentration:** In the straps where they leave the cams. FEA at 26 deg gives 5.67% peak normal strain with 0.4 mm straps. Peak stress concentrates at the contact regions instead of spreading along the strap, which the authors argue helps fatigue.
- **Articulation resistance:** Stiffness similar to or slightly below a leaf hinge (regression slope 8.48 against 9.41 and 2.70 for the two leaf designs). Range over 180 deg.
- **Transverse resistance:** It survived more than 30 mm lateral deflection and first broke at 5 N, while leaf hinges broke or yielded below 1.5 N.
- **Surface continuity:** Not a covering. The straps are internal.
- **Manufacturing:** One SLS part. Strap-wrapping geometry on FDM TPU is feasible but untested here.
- **TPU single-material:** Plausible (geometry only).
- **Lesson for us:** Its strain-limiting idea transfers: **let the thin strip wrap onto a support of prescribed radius** so that the bending radius, and hence strain, is set by geometry and not by the load. A dorsally retreating fold that wraps around the pin housing (8 mm diameter, so r = 4 mm, giving ε ≈ 5% for t = 0.4 mm) uses the same idea. The joint itself does not match our kinematics.

### 1.6 Seamless compliant flap with transition surfaces (FlexFoil ACTE)

**[B10] Miller, E. J., Cruz, J., Lung, S.-F., Kota, S., Ervin, G., Lu, K.-J., Flick, P.** "Evaluation of the Hinge Moment and Normal Force Aerodynamic Loads from a Seamless Adaptive Compliant Trailing Edge Flap in Flight." *AIAA SciTech 2016*, AIAA 2016-0038. https://doi.org/10.2514/6.2016-0038 (NASA copy: https://ntrs.nasa.gov/citations/20160000870) **(full text)**

**[B11] Miller, E. J., Lokos, W. A., Cruz, J., Crampton, G., Stephens, C. A., Kota, S., Ervin, G., Flick, P.** "Approach for Structurally Clearing an Adaptive Compliant Trailing Edge Flap for Flight." NASA NTRS 20150019388 (SFTE symposium paper, 2015). https://ntrs.nasa.gov/citations/20150019388 **(full text)**

- **Principle:** Distributed compliance. Every part of the structure takes a small elastic strain, so the flap reaches -9 to +40 deg camber (ground) "without overstressing any part". 24-inch inboard and outboard **transition surfaces** blend the flap into the fixed wing, and closeout panels make the boundary seamless.
- **Deformation space:** Inside the aerofoil.
- **Strain concentration:** Deliberately spread out ("very small amount of linear elastic strain").
- **Articulation resistance:** Not separable from the actuation loads.
- **Transverse resistance:** Flight loads carried (hinge moment and normal force measured).
- **Surface continuity:** Seamless.
- **Manufacturing:** Aerospace-grade, proprietary. The construction and material of the transition surfaces are **not described** in these papers (an "elastomeric gap seal" appears in NASA press material only, so it is **UNVERIFIED**).
- **Lesson for us:** Only the general design rule transfers: spread strain over the available length. It cannot rescue a 96% shortening.

### 1.7 Living hinges in FDM TPU

**[B12] Balderrama-Armendariz, C. O., MacDonald, E., Valadez, E. D., Espalin, D.** "Folding endurance appraisal for thermoplastic materials printed in fusion deposition technology." *Proc. 27th Solid Freeform Fabrication Symposium*, 2016, pp. 2348ff. https://utw10945.utweb.utexas.edu/sites/default/files/2016/188-Balderrama-Armendariz.pdf **(full text)**

**[B13] Balderrama-Armendariz, C. O., MacDonald, E., Roberson, D., et al.** "Folding behavior of thermoplastic hinges fabricated with polymer extrusion additive manufacturing." *Int. J. Adv. Manuf. Technol.* 105, 233–245, 2019. https://doi.org/10.1007/s00170-019-04196-x **(secondary, search snippet of the abstract)**

- **Principle:** A thin printed hinge web folded through 180 deg.
- **Results:** In B12, NinjaFlex (85A) hinges were folded 180 deg at 2.22 Hz. The test was **stopped at 2 million cycles with no visible damage** in the fold area, while PLA and nylon failed below 200 cycles and PETG below 900. TPU carried only 0.59 kgf axially. Specimens were pre-folded 10 times at 80 °C. The hinge thickness is in a figure only (**UNVERIFIED** in text). B13 reports TPU at more than 2 million cycles and PP at about 1 million (snippet).
- **Deformation space:** The fold radius plus the two folded legs.
- **Strain concentration:** At the hinge web, which is where it belongs.
- **Articulation resistance:** Low (thin web).
- **Transverse resistance:** Low on its own. A hinge is a mechanism.
- **Surface continuity:** Continuous material, but a crease (V or groove) at the fold.
- **Manufacturing:** Trivial.
- **TPU single-material:** Yes.
- **Lesson for us:** A thin TPU hinge line survives a very large number of full 180 deg folds. The fold itself is not the fatigue risk. Concentrations at the hinge-to-plate transition and the Z-direction (interlayer) strength are (Section 4).

### 1.8 Corrugated and large-displacement flexures

**[B14] Wang, N., Liang, X., Zhang, X.** "Pseudo-rigid-body model for corrugated cantilever beam used in compliant mechanisms." *Chinese Journal of Mechanical Engineering* 27, 122–129, 2014. https://doi.org/10.3901/CJME.2014.01.122 **(secondary)**

**[B15] Wang, N., Liang, X., Zhang, X.** "Stiffness analysis of corrugated flexure beam used in compliant mechanisms." *Chinese Journal of Mechanical Engineering* 28, 776–784, 2015. https://doi.org/10.3901/CJME.2015.0414.042 **(secondary)**

**[B16] Jacobsen, J. O., Chen, G., Howell, L. L., Magleby, S. P.** "Lamina Emergent Torsional (LET) Joint." *Mechanism and Machine Theory* 44, 2098–2109, 2009. https://doi.org/10.1016/j.mechmachtheory.2009.05.015 (preprint: https://scholarsarchive.byu.edu/context/facpub/article/2568/viewcontent/Pre_print_of_LET_Joint.pdf) **(metadata only)**

- **Principle:** Corrugation (B14, B15) increases a flexure's effective length within a given footprint, giving more range and lower stiffness. B14 reports from FEA that a corrugated beam deforms more than a straight one under the same load. The LET joint (B16) puts rotation into torsion bars, so a sheet can fold through large angles at low strain.
- **Deformation space:** Corrugation needs out-of-plane amplitude. The corrugation itself is the surface texture.
- **Strain concentration:** At the corrugation crests.
- **Articulation resistance:** Low.
- **Transverse resistance:** Low to moderate (corrugations collapse).
- **Surface continuity:** A corrugated face is **not** smooth. It is acceptable only if it sits behind a smooth outer plate.
- **Manufacturing:** Easy in TPU.
- **TPU single-material:** Yes.
- **Lesson for us:** A corrugated or serpentine strip works as a **hidden dorsal element**, for example to tie a floating plate to the pin housing (1.9). It cannot serve as the face. A LET-type fold needs in-plane width that a 1-DoF finger bridge does not have to spare.

### 1.9 Contact-aided compliant mechanisms

**[B17] Mankame, N. D., Ananthasuresh, G. K.** "Contact Aided Compliant Mechanisms: Concept and Preliminaries." *ASME DETC 2002*, 27th Biennial Mechanisms and Robotics Conf., pp. 109–121. https://doi.org/10.1115/DETC2002/MECH-34211 **(metadata only)**

- **Principle:** Contact with a fixed or moving surface during deformation changes the effective boundary conditions. This yields one-sided stiffness and prescribed paths that a contact-free compliant mechanism cannot reach.
- **Lesson for us:** This is the mechanism-theory name for what B5 calls a "supported" fold. Contact against the pin housings or a crossed link limits how far the fold goes and carries contact loads (Section 2).

### 1.10 Hollow and bellows elastomer structures in FDM TPU

**[B18] Torzini, I., Puggelli, L., Volpe, Y., Governi, L., Buonamici, F.** "Characterization of fatigue behavior of 3D printed pneumatic fluidic elastomer actuators." *Int. J. Adv. Manuf. Technol.* 134, 2725–2736, 2024. https://doi.org/10.1007/s00170-024-14216-0 (CC BY) **(abstract)**

Also from the earlier survey: Miyama et al. [S1.4] (dorsal wrinkles and palmar holes in a printed skin), Egli et al. [S1.1] (stacked hexagonal origami pleats, thickened palmar sections so the skin does not buckle into the joint), Tavakoli et al. [S1.2] (cast skin buckles at the palmar fold unless relieved).

- **Principle:** A bellows absorbs length change by many alternating folds. B18's FFF-TPU bellows actuators averaged **6410 cycles** to failure at 3 bar, against 3439 cycles at 1 bar for cast silicone.
- **Deformation space:** Alternating folds point **both** outward and inward. On a palmar bridge the outward folds point at the object.
- **Strain concentration:** At every fold crest. In B18, failure starts at print defects (interlayer).
- **Articulation resistance:** Moderate. Egli reports up to 10 deg ROM loss and a pull toward extension. Miyama reports tendon tension falling from 87.8 to 52.7 N once palmar holes and dorsal wrinkles were added.
- **Transverse resistance:** Low (the pleats collapse).
- **Surface continuity:** Pleated, not smooth.
- **Manufacturing:** Easy (FDM), but air-tightness is not needed here.
- **TPU single-material:** Yes.
- **Lesson for us:** A two-sided bellows violates the "no outward buckling/pinching" requirement. A **one-sided pleat** (every crest pointing dorsally) is the admissible subset. That is the "inward-folding crease" (Section 2), the same rule the human palmar flexion crease follows [S4.5].

### 1.11 Origami and kirigami continuous surfaces

**[B19] Dudte, L. H., Vouga, E., Tachi, T., Mahadevan, L.** "Programming curvature using origami tessellations." *Nature Materials* 15, 583–588, 2016. https://doi.org/10.1038/nmat4540 **(metadata only)**

Also from the earlier survey: kirigami skins [S2.1, S2.2], inverse-designed kirigami [S5.2], and Egli's hexagonal origami [S1.1].

- **Principle:** Fold patterns program a global shape (curvature, contraction) from rigid facets and creases. Kirigami cuts program stretch.
- **Lesson for us:** Only a degenerate case is useful here, a single crease or a crease pair with a mountain/valley assignment that sends the fold dorsally. Kirigami gives stretch, not shortening, and pops out of plane toward the object [S2.1]. It does not apply.

---

## 2. What applies to our prescribed motion

### Classification by deformation mode

| Principle | Mode | Fits a dorsally retreating fold with a smooth face? |
|---|---|---|
| GATOR / MorphCore stretch skin [B3, B4] | in-plane stretch, λ up to about 1.6 | **No.** Our face shortens by 96%. A face sheet in compression buckles [B2]. Only the scaling rule (core height for transverse stiffness) transfers. |
| Kirigami / auxetic stretch [S2.1–S2.3, S5.2] | stretch with out-of-plane pop-out | **No.** Wrong sign of strain, and it pops toward the object. |
| Hinged-fairing skin with pivoting or floating ribs [B1, B2] | continuous skin over a hinge, intermediate supports | **Partly.** The skin-in-compression part fails for us. The **intermediate support turning at a fraction of q** transfers (see design reading below). |
| Foldable supported mid-section [B5, B6] | stiff plates and hinge ligaments, fold out of plane, smooth in both end states | **Yes, the best match.** It removes length by folding, not stretching, and keeps the face smooth and supported. |
| Single inward crease / one-sided pleat [B12, S1.1, S4.5] | living-hinge fold with prescribed direction | **Yes.** The minimal form of B5. A TPU hinge survives more than 2 million 180 deg folds [B12]. |
| Two-sided bellows [B18, S1.1] | alternating folds | **No** as the face (outward crests pinch). Acceptable only behind a face plate. |
| Wrapping strip on a fixed radius (CRCJ idea) [B9] | bending with geometry-limited radius | **Yes, as the strain limiter for the fold:** let the fold wrap around a pin housing. |
| RCM joint kinematics [B7, B8] | change the joint so the surface length is invariant | **Not applicable as a bridge.** But it reframes the job: our four-bar already makes the face corners nearly meet at 120 deg, so the bridge only has to retract. |
| Corrugated / LET flexure [B14–B16] | long effective flexure in a small footprint | **Only hidden**, as dorsal connectors, never as the face. |
| Contact-aided support [B17] | contact switches stiffness one-sidedly | **Yes, essential** for transverse stiffness of a folding bridge. |
| Hollow bridge (tube or closed loop) | the outer wall still has to shorten | **Not by itself.** A hollow section only helps if its outer wall is itself one of the folding plates. Internal relief (a hollow underneath) is useful as **room for the fold to retreat into**, not as a deformation mode. |

### Design reading (our inference from the sources above, not a claim of any single paper)

1. **Two-plate inward fold (B5 + B12).** The face is two TPU plates, about 1 to 1.5 mm thick, each anchored to one pad's face corner. They meet at a thin hinge line (about 0.4 mm). A mountain/valley bias, given by a pre-bent rest shape and a notch on the dorsal side, sends the hinge dorsally, so the two plates form a V that opens toward the object and closes as q grows. At q = 0 the plates are nearly coplanar and the face is closed. At q = 120 deg the pad corners are 0.9 mm apart and the plates have rotated down into the joint. The plates are stiff in bending (t³ scaling, [B3] Principle 3), so the face does not wrinkle. All the strain sits in the hinge lines.
2. **Fold retreat path.** The volume check (Section 0) says the folded material cannot stay between the pad ends. The hinge has to travel dorsally past the mount line, between the 8 mm pin housings. A wrap or contact surface on a housing (B9, B17) sets the fold radius (r ≈ 4 mm gives about 5% strain at t = 0.4 mm) and acts as the hard stop that carries palmar contact loads. Without that support, pressing on the V drives it further dorsally (a mechanism), so transverse stiffness comes from **contact, not from the TPU**.
3. **Floating-rib analogue (B1, B2).** If one V cannot follow the corner motion without stretching the plates, use a three-plate (two-hinge) fold. Tie the middle plate to a body that turns by roughly q/2. Candidates are a crossed link of the four-bar, or a hidden corrugated tether to a pin housing. This is B1's "pivoting rib" and B2's "floating rib", which suppressed compression-side buckling at any pre-strain.
4. **Not to do.** Do not pre-stretch a flat face sheet: B2 needs at least 10% pre-strain just to reach 20 deg, against our 96% shortening. Do not use two-sided bellows or kirigami on the object side. Do not rely on a bulky hollow tube, since its outer wall has the same shortening problem.

---

## 3. Torque and contact-load expectations (qualitative, from sources)

- Egli [S1.1]: a pleated silicone skin over rolling joints costs up to about 10 deg of ROM and gives a net extension torque.
- Miyama [S1.4]: a continuous palmar membrane cost about 1.7 times the flexion tendon tension (87.8 N against 52.7 N with holes and wrinkles).
- B12: TPU hinge webs fold at loads too small to matter, so the torque of a plate-and-hinge bridge is dominated by the hinge web thickness (∝ t³) and any contact friction.
- B2: every fairing variable trades torque against cross-section distortion, so the TPU bridge will face the same torque/stiffness trade-off. Supports (ribs) reduce distortion at a small torque cost.

---

## 4. TPU material data

D = manufacturer datasheet. M = measured in a peer-reviewed paper. "Printed" means FFF specimens per the source.

| Material | Shore | Tensile / Young's modulus | Elongation at yield | Elongation at break | Specimen / method | Fatigue / cyclic | Source | Type |
|---|---|---|---|---|---|---|---|---|
| NinjaTek NinjaFlex | 85A | 12 MPa (1800 psi) | 65% | 660% | ASTM D638 (specimen type not stated) | n/a | https://ninjatek.com/support/technical-specs/ | D |
| NinjaTek Cheetah | 95A | 26 MPa (3800 psi) | 55% | 580% | ASTM D638 | n/a | same | D |
| NinjaTek Armadillo | 75D | 396 MPa | 18% | 295% | ASTM D638 | n/a | same | D |
| UltiMaker TPU 95A (TDS v3.x, 2017) | 95A | 26.0 MPa | 55% (yield stress 8.6 MPa) | 580% | ASTM D638, printed XY bars (UM2+, 0.3 mm layers) | n/a | https://www.utwente.nl/en/rpl/Data%20sheets/Ultimaker%203/TPU%2095A.pdf | D |
| UltiMaker TPU 95A (TDS V2.01, 2025) | 96A / 48D measured | 67 ± 6 MPa (XY), 67 ± 2 (YZ), **56 ± 3 (Z)** | "No yield" | >560% (XY), >700% (YZ), **82 ± 18% (Z)** | ASTM D3039, 1 mm/min (modulus), printed, 100% infill | n/a. Flexural modulus 55–63 MPa | https://um-support-files.ultimaker.com/materials/2.85mm/tds/TPU-95A/TDS-TPU95A-V2.01-250915.pdf | D (printed) |
| BASF Ultrafuse TPU 85A (TDS v2.5) | 85A | 20 MPa (XY), 27 MPa (ZX) | n/a. Stress at 50%: 7.2 (XY) / 6.2 (ZX) MPa | 600% (XY), **320% (ZX)** | ISO 527, FFF specimens, 1 mm/min for modulus | Compression set 26% (23 °C, 72 h) | https://move.forward-am.com/hubfs/AES%20Documentation/Flexible%20Filaments/TPU%2085A/TDS/Ultrafuse_TPU_85A_TDS_EN_v2.5.pdf | D (printed) |
| BASF Ultrafuse TPU 95A (TDS v1.0) | 92A (3 s) | 48.4 MPa (XY), 46.7 MPa (ZX) | n/a. Stress at 50%: 8.3 / 7.9 MPa | 661% (XY), **192% (ZX)** | ISO 527, printed (XY flat, ZX upright) | Compression set 38% (23 °C, 72 h) | https://cdn.shopify.com/s/files/1/0264/8791/4555/files/Ultrafuse_TPU_95A_TDS_EN_v1.0.pdf | D (printed) |
| Bambu TPU 95A | 95A | 9.2 ± 0.4 MPa (XY), 7.8 ± 0.5 (Z) | n/a | >700% (XY), >500% (Z) | ISO 527, annealed 70 °C 12 h; "not for design reference" | n/a | https://cdn.shopify.com/s/files/1/0645/5876/0155/files/Bambu_TPU_95A_Technical_Data_Sheet.pdf | D (an outlier, likely a different modulus definition) |
| NinjaFlex, printed face sheet | 85A | **30.4 MPa** initial linear | Linear to about λ = 1.1 (10%), softening above | Panel failure λ ≈ 2.75–2.97 | Printed 0.2 mm skin, tensile | 3 and 10 cycles: strong hysteresis, first-cycle softening (Mullins-like), no permanent set after 3 weeks of relaxation | Heeb et al. [B4] https://doi.org/10.1088/1361-665X/ac71ed | M |
| NinjaFlex, printed | 85A | **8.1–19.5 MPa** (fitted at 4–6% strain). Infill-only 8.14 / 15.84 / 17.63 MPa at 225 / 235 / 250 °C; wall-only 15.36 / 18.73 / 19.48 MPa | n/a | n/a (tested to about 200% engineering strain) | Printed, tensile | Not reported | Gallup, Trabia, O'Toole, Fahmy, *Polymers* 17(1):26, 2025 (online Dec 2024), https://doi.org/10.3390/polym17010026 | M |
| NinjaFlex / Armadillo (as used in FE) | 85A / 75D | 22.9 MPa / 396 MPa, ν = 0.48 | "65% strain before yield" / 18% | n/a | Linear-elastic model taken as valid below 10% strain | n/a | Mahid et al. [B2] | D/M mix (source of 22.9 MPa not traced, **UNVERIFIED**) |
| NinjaFlex living hinge | 85A | n/a | n/a | n/a | Printed hinge, 180 deg folds at 2.22 Hz | **More than 2×10⁶ cycles, no visible damage** (test stopped) | Balderrama-Armendariz et al. [B12] | M |
| FFF TPU bellows actuator | not stated in abstract | n/a | n/a | n/a | Inflation cycles at 3 bar | Mean 6410 cycles to failure | Torzini et al. [B18] | M |
| TPU plate (not printed), "80AE" | about 80A | n/a | n/a | n/a | Load-controlled tension-tension, R = 0.1, 5 Hz | Stress amplitude 23.0 MPa at 3×10³ cycles, 13.1 MPa at 10⁶, reported limit 10.25 MPa at 10⁷ (internal inconsistencies noted in the paper) | Wang, Tang, He, Wang, *Polymers* 15(4):899, 2023, https://doi.org/10.3390/polym15040899 | M (not FDM) |

### Reading the table

- **Modulus depends on the source and method by a factor of up to 3 to 7 for the same grade.** NinjaFlex measures 8 to 30 MPa printed against a 12 MPa datasheet value. TPU 95A ranges from 26 MPa (old TDS, D638) to 67 MPa (new TDS, D3039 at 1 mm/min), with 48 MPa from BASF. For design, use measured printed values and characterize our own coupons at our print settings. Nozzle temperature alone moved NinjaFlex from 8 to 18 MPa (Gallup et al.).
- **"Yield" values (55–65%) are not allowables.** Printed TPU is linear only to about 10% (Heeb [B4]; Mahid [B2] assume linear behaviour below 10%), shows Mullins-type first-cycle softening and hysteresis [B4], and the new UltiMaker TDS reports no yield point at all.
- **Interlayer (Z) direction is the weak axis.** UltiMaker 95A breaks at 82% in Z against more than 560% in XY. BASF 95A gives 192% (ZX) against 661% (XY). Hinge lines must be printed so the fold strain runs **along** extrusion paths, never across layer interfaces.
- **No strain-controlled fatigue (ε–N) curve for FDM TPU was found.** The available evidence is the >2×10⁶-cycle 180 deg living-hinge result [B12], the bellows inflation data [B18], and stress-controlled data on non-printed TPU (Wang et al. 2023). A design allowable of about 10% peak cyclic strain at the hinge line is **our engineering choice**, based on the linear range in [B4] and [B2]. It is not a sourced fatigue limit.

---

## 5. Unverified or not inspected

- B1 and B5 full texts (structural diagrams) could not be opened (publisher 403). The statements above come from abstracts and repository pages only. In particular, B5's fold direction relative to the surface is **UNVERIFIED**.
- B7 and B8 full texts were not accessed. Mechanism details come from the IROS abstract and the 2020 Waseda thesis synopsis.
- B13 abstract numbers come from a search snippet only.
- The material of the ACTE transition surfaces is not stated in B10 or B11 ("elastomeric gap seal" is from NASA press material only).
- The 22.9 MPa NinjaFlex modulus in B2 has no traced source.
- B14–B17 and B19 were checked at metadata level only and are cited for the principle, not for numbers.
