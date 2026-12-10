Archived 2026-12-10: the SSoT as it stood before it was reduced to the manuscript's content; section numbers unchanged.

# CoDe Hand — North Star

This is the top document of the SSoT. It fixes the paper's story and its contributions: the problem, what CoDe solves, the contributions claimed and the order in which the paper tells them. Concepts only; how they are shown is decided below it. Every other SSoT file and the manuscript follow it; when they disagree, this file wins.

## In one sentence

On servo-driven research hands a contact interface beyond the fingertip either does not fit, or, once the finger is redesigned to fit it, brings the hand's change into every measurement; CoDe makes room for thick proximal pads at the required flexion (C1) and, when the finger's morphology must change for a new interface, keeps first what decides whether the hand's commands still act the same on the object: how its contact surfaces move, its contact motion, and where the proximal one sits on the hand, rather than its skeleton (C2), so that the contact interface can be studied independently of the finger that carries it.

## The question

**When a hand's morphology must change, what must be kept first so that the same commands still handle an object the same way?** Morphology here is the finger's skeleton (its links and joints) together with the contact surfaces it carries. The object meets the contact surfaces, not the skeleton. For a hand whose commands do not sense contact, the answer is the contact-surface motion, not the skeleton. A command that is re-referenced at touch from sensed contact absorbs the contact-surface change, and what is left to keep is the skeleton. The two answers form a pair: what must be kept depends on whether the command knows where contact is.

## The problem

Contact is central to dexterous manipulation, and the contact interface sets that contact. Many research hands are chains of servos at the joints, because such hands are easy to build, model and simulate.

- **P1 — No room beyond the fingertip.** Servos and joints occupy the space a contact interface needs. A proximal pad must be thin or cost range of motion, and every new interface is a redesign. Interfaces, and the manipulation studied with them, gather at the fingertip; the lack of room and the fingertip focus reinforce each other (an observation that motivates the work, not a claim).
- **P2 — The redesign becomes a second variable.** A thicker interface forces the finger's morphology to change, so a measured difference mixes the interface with the finger's kinematics. Keeping the skeleton does not help: the object meets the contact surfaces, not the skeleton.

Why P2 matters beyond interface studies (user, 2026-12-08): a hand's contact interfaces are revised often (a pad, a skin, a sensor), and each revision that redesigns the finger changes how its commands act on the object, so the policy and its impedance are tuned again; an interface comparison inherits the same change. The cause is simple and stated as such: the object meets the contact surfaces, not the links. What is new is to make the contact motion a design target and to realize it in a mechanism.

Why practice keeps the skeleton (user, 2026-12-08; a structural argument, not a survey): in a pin-jointed finger the joints and links are the design, and the pin must stay above the interface's mount (C2.1), so the only motion a pin-jointed redesign can keep is the skeleton's; the joint leaves no other choice. Retargeting keeps fingertip and keypoint positions by construction. The claim is not that designers prefer the skeleton.

The cost (user, 2026-12-08): keeping the contact motion gives up the skeleton motion, so tasks at the fingertip's end follow the skeleton (Not claimed); the paper states this cost in the Introduction, not only in the Conclusion.

## What CoDe does

- **Remote actuation:** the servo leaves the joint and drives it through a linkage, freeing the space under the joint. → P1
- **Polycentric articulation (the CFL):** the point the distal phalanx turns about can sit near the contact face, so a thick pad fits under the joint. → P1
- **The contact motion as the redesign target:** a redesign keeps how the contact surfaces move relative to each other (the finger's contact motion, seen from the proximal phalanx), not how the skeleton moves. → P2
- **The contact surfaces' place:** because the CFL's turning point is set by its linkage and not by its pins, the pins can leave the link line and the proximal pad can mount deeper, so a thicker pad need not push the proximal contact surface away from the MCP axis. → P2

## Contributions

Two contributions, one per problem. Each is a claim to be tested, with a stated way to fail, and each is checked on hardware in the next stage.

- **C1 — A finger with room for thick pads.** A remote-actuated CFL finger meets its required flexion and keeps more contact surface than a servo-at-joint finger at every pad thickness and required flexion. *Fails if* the servo-at-joint finger matches it in any condition.
- **C2 — A redesign that keeps the contact motion.** (2026-12-02: 'contact motion' throughout, as the paper; 'contact kinematics' and the Jacobian are only the formal objects of report/KiT/study2/formulation.md A.6.3)
  1. A fixed axis cannot keep it within the finger's packaging when an interface changes depth: it would have to move down with the contact surfaces into the interface's space, while its pin and lugs must stay above the interface's mount; the change then has a lower bound. (2026-12-02, user: the claim is packaging-constrained feasibility, not a theoretical impossibility; a linkage separates the pole from the pins.)
  2. The CFL can keep it, well inside that bound, at near-best contact surface, and with its pins off the link line it can also keep the proximal contact surface near its place on the hand.
  3. Keeping it lets the interface be studied independently of the finger: under joint commands that do not sense contact (the impedance setpoint a servo hand runs, reused or re-referenced from the kinematics), the part of a measured interface effect that a redesign adds follows the change in the contact motion, not the skeleton's; the rest of the kinematics may change. Under commands re-referenced at sensed touch, the part that remains follows the skeleton instead.

  4. In a whole-hand task, where the object meets the palm and the thumb as well as the finger, how much of a policy learned on the original hand carries over to a redesign follows how far the redesign moved its proximal contact surface, and, at the same place, how much it changed the contact motion.

  *Fails if*, under contact-unaware commands, another design quantity predicts the added part as consistently (3), or if the transfer does not fall with the proximal contact surface's shift (4).

## How the paper tells it

1. **Introduction** (user, 2026-12-08, replacing 2026-12-02's opening question): (a) contact interfaces are revised often and each one integrated by redesigning the finger changes how the hand's commands act on the object, so the policy is retuned and an interface comparison mixes in the redesign; (b) the cause, in one sentence: the object meets the contact surfaces, not the links; (c) control-side adaptation compensates but adds variation; on the design side a pin-jointed finger can keep only its skeleton when the interface depth changes, and keeping the skeleton fails badly (the 7 mm hold); (d) the answer and what is new: place the joint's center of rotation relative to the contact surfaces so that the contact motion becomes a design target, realized by the CFL in the CoDe Hand; (e) the cost: the skeleton motion is given up, and a task at the fingertip's end follows the skeleton; then C1 and C2, without mathematics. The servos' room problem is told in the Design section.
2. **Design** (user, 2026-12-02): CoDe's aim and the two requirements (interface clearance, contact motion), both set by the pole; then (A) the pole and why CoDe uses the CFL: the contact motion changes only if the pole moves relative to the contact surface, a thicker interface makes the added depth a budget that contact and skeleton motion share (CoDe spends it on the skeleton), a fixed pin spends it all on the contact motion and forces a gap, the CFL's pole reaches the contact surfaces (C2.1); (B) the CFL finger and its two design problems (C1, C2.2); (C) the comparison with three other joints (evidence for C1 and C2.2).
3. **Evidence for C1**, then **evidence for C2**: what keeping the contact motion costs, then what it buys (the interface can be studied independently, and a policy carries over to the redesigned hand).
4. **Conclusion:** the hardware stage, and big-picture limitations with future work.

## Not claimed

Keeping the proximal contact surface in place at every thickness (a pad thicker than the original pad and its mount together still pushes it out); that interfaces gather at the fingertip because of the lack of room; interfaces of every shape and kind; a hand that manipulates better than others; a best contact interface; that the CFL beats every remote-actuated design; that keeping the contact motion preserves a policy's performance or is the only thing to keep under every control protocol (under commands re-referenced at sensed touch the skeleton matters); that embodiment differences in manipulation in general come from the contact surfaces rather than the skeleton; exact independence (it holds within a tolerance); that more skeleton change is better; that the measurement holds in every manipulation task (it fails for in-hand rolling, and contact at the fingertip's end follows the skeleton's tip); physical accuracy of a contact model without validation.
