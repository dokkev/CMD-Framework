# Keep in Touch — North Star

These files follow the manuscript (`../ContactCentricDesign-RSS2027`, commit `3d2d82c`) and hold only what it says; how the manuscript is written is in `paper-rss/SSoT.md`.
Content that is not in the paper lives in `report/KiT/` (formulations in `report/KiT/study*/formulation.md`, the previous SSoT in `report/KiT/legacy/ssot_2026-12-10/`).

This file gives the direction the paper pursues. The mathematics and what each experiment verifies are in [research-objective.md](research-objective.md).

## In one sentence

Contact-centric design (CoDe) redesigns a finger for a thicker contact interface while preserving how the contact surfaces move (contact motion) rather than how the links move (skeleton motion), so that the same commands and learned policies can be reused and the interface's effect is measured with little distortion.

## The problem

- Contact interfaces (pads, skins, tactile sensors) are the last physical layer through which a policy acts on the world, and a hand's interfaces change often.
- Integrating a new interface usually means redesigning the finger around it, because rigid links are easier to change than a sensorized or compliant interface.
- The redesign often changes how the contact surfaces move. An object meets these surfaces, not the links, so the redesign changes how a learned policy acts on the object.
- Two consequences: the policy must be tuned again after every revision, and the measured effect of a new interface is distorted by the redesign.
- Control-side remedies (retargeting, policy adaptation, cross-embodiment learning) compensate for the kinematic change, but the policy then changes with the interface, which adds variation to the measured effect.
- On the hardware side a redesign faces a choice: when the interface depth changes, it cannot preserve both contact motion and skeleton motion.
- A finger with pin joints can preserve only the skeleton motion, since each pin must stay above the interface's mount. Retargeting likewise preserves fingertip and keypoint positions.
- Preserving the skeleton does not preserve the effect: a skeleton-preserving redesign for a 7 mm interface keeps the fingertip path within 0.3 mm but distorts the measured interface effect in a power-grasp hold by 222% (Sec. I; Table I).

## The question

Which motion should a redesign preserve so that, without adapting the policy, the interface's effect is measured with minimal distortion?

## What CoDe does

- **Insight.** Freeing the joint from a fixed pin turns contact motion into a design target. A redesign can then keep the contact motion under a thicker interface, so less retargeting and policy adaptation is needed.
- **Design.** CoDe designs the articulation around the contact surfaces rather than the links: it places the joint's center of rotation (the pole) relative to the contact surfaces.
- **Two effects of pole placement.** Placing the pole near the contact surfaces gives thicker interfaces clearance, and preserving the pole relative to the proximal contact surface preserves contact motion. The skeleton is left free to change.
- **Realization.** The CoDe Hand uses a crossed four-bar linkage (CFL) at the PIP joint and off-joint commercial smart servos, which keep the platform accessible.

## Position against prior work

- Prior hands make room for interfaces or use compact joints (tendon and linkage drives, rolling-contact and crossed four-bar joints, remote-center-of-motion fingers). They do not address which motion a finger should preserve when its contact interface changes.
- Other work adapts the hand (co-design), the policy (cross-embodiment learning) or the interface (shared tools). Each adds variation to the measured interface effect.
- This paper changes the interface and redesigns the finger to preserve its contact motion, so the same commands and learned policies are reused to isolate the interface's effect.

## Contributions

As the manuscript states them (Sec. I):

1. **Contact-centric articulation design.** Placing the joint's center of rotation relative to the contact surfaces, to accommodate new interfaces while preserving contact motion.
2. **The CoDe Hand.** A built, servo-driven platform for contact-interface studies that accepts thicker interfaces than servo-at-joint fingers and preserves contact motion across them.
3. **Contact motion as the redesign criterion.** Evidence that, without adapting the control, distortion in measured interface effects follows changes in contact motion more closely than skeleton motion, and that a learned policy deviates least on the redesign that preserves the motion at its task's contact.

## The headline results

- Changes in contact motion correlate more strongly with effect distortion than changes in skeleton motion (Sec. IV Q1, Fig. 4).
- Against skeleton-preserving and coverage-optimized redesigns, CoDe has the lowest distortion across two simulators and all tested contact models; in the 7 mm power-grasp hold its median distortion is 10%, against 222% and 124% (Abstract; Table I).
- An oracle that matches contact forces removes most of the distortion; CoDe keeps it small without contact-force feedback, the setting of servo hands under current-based impedance control (Sec. IV Q2; Sec. V).
- Transferred without adaptation, learned policies deviate least on the redesign that preserves motion at the task-relevant contact surface (Sec. IV Q3, Fig. 5).
- Conclusion drawn: interfaces such as tactile skins and compliant pads can be compared on redesigned fingers under the original control (Sec. V).

## The cost and the limits the paper states

- **The cost of leaving the skeleton free.** In tasks that act through the fingertip, the skeleton-preserving redesign deviates less than CoDe (Sec. I; Sec. IV Q3).
- **Which motion to preserve depends on the task.** Policy reuse requires preserving the motion at the task's contact; tasks use different contacts and can favor different redesigns (Sec. IV Q3).
- **The evidence is simulated** and is presented as preliminary (Sec. IV; Sec. V).
- **Contact motion is not isolated** from the contact stiffness that changes with it (Sec. V).
- **The distortion is not removed.** It grows with the contact-motion change the CFL leaves, to 38% at 9 mm (Sec. V).
- **An effect distortion is not a performance loss.** It says how far the effect measured on a redesign is from the effect measured on the original hand (Sec. IV Setup).

## Next step and what would challenge the principle

- Next goal (Sec. V): build the CoDe and Skeleton fingers for the CoDe Hand, measure the effects of contact interfaces on them and on the original fingers under the original control, and transfer policies learned in simulation to them.
- A larger distortion on CoDe than on Skeleton would challenge the principle (Sec. V).
- The manuscript's Hardware subsection and Fig. 6 are placeholders until measured; see research-objective.md §8.
