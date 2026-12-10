# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Study 3 measurement: the pull-out of ``two_pad_wrench.py`` with truly deformable (tetrahedral FEM) pads in Newton
directly, on SolverVBD or SolverXPBD. Status 2026-12-02: no configuration passed Gate 0, so there is no Table I row
(docs/experimental/newton_compliant_pad.md).

    uv run python scripts/study3_measurement/newton_compliant_pad.py run --solver vbd|xpbd --hand O|U|mrmid_free|conv_e25
        --mu 1.3|2.0 [--radius_mm 15|20] [--finger kinematic|dynamic] [--finger_command impedance|position] [--only N]
    uv run python scripts/study3_measurement/newton_compliant_pad.py material --solver vbd|xpbd
    uv run python scripts/study3_measurement/newton_compliant_pad.py analyze

Scene: one Newton world per placement and load direction (e17 placements, ``two_pad_grasps.json``), all worlds at the
origin. The middle finger only, holding a cylinder one third of ``two_pad_wrench``'s (length 70/3 mm, mass 50/3 g, the
same radius) with one third of its load rate, ceiling and contact-loss threshold: each finger there carries one third
of the load on identical geometry, so F_limit here is per finger.

Pads: each middle-finger pad is a tetrahedral grid of the description's box (3 mm on O, 7 mm on the redesigns), cells
of about 1.25 mm along the length, 4 across the width, about 1.75 mm through the thickness. One material for every hand,
LUMO-Framework's validated SolverVBD silicone (mu 98.5 kPa, lambda 9.75 MPa, 990 kg/m^3, 10 Pa s) and VBD contact
(3e4 N/m, 0.282 N s/m, margin 0.1 mm, 10 iterations); vertex contacts (full-surface contact tunnels intermittently).
Friction: VBD mixes particle-shape pairs as sqrt(mu_p mu_s), XPBD as (mu_p + mu_s) / 2; the cylinder keeps mu = 1 and
the particle coefficient is set so the pair's coefficient is ``--mu``.

``--finger dynamic``: the hand's USD articulation (four-bar loop, servo PD, armature emulated as body inertia) inside the
solver, the pads' mounting layer either kinematic with an explicit reaction wrench (unstable) or bonded by Newton's
experimental ``SolverCoupledADMM.add_body_particle_attachment`` (hand and pads+cylinder as two entries).
``--finger kinematic`` (default; LUMO's fixed boundary): proximal and distal phalanges are kinematic bodies posed from
the hand's own closure table (loop residual < 1e-6 mm), the pads' mounting layer is reset to the phalanx pose on both
state buffers every substep; the flexion and MCP angle follow either the command (position hold) or a quasi-static
impedance (K_q = 5 N m/rad, MCP the servo's kp, relaxed each control step against the pads' measured forces). The
cylinder is a free body (VBD particle contacts do not act on a D6-jointed link), static while held and released by a
30-step mass ramp.

Protocol otherwise as ``two_pad_wrench`` condition A (control step 1/30 s; close to q0 + 5 deg over 40 steps, hold 30,
release 30, settle 90 = Gate 0, then the load ramp along +x, +x-z, -z, -x until slip (pad contact patch's mean
tangential speed > 10 mm/s), contact loss or collapse (5 mm)). Pad forces are the gradient of the solver's own element
energy at the mounting nodes. Gates (fixed in this file before any Newton run, never loosened): Gate 0 as
``two_pad_wrench``, loop residual <= 1 mm, finite state, no inverted element and pad penetration <= 0.5 mm until
F_limit, and the material check (shear stiffness of a 7 mm block within 25 % of linear elasticity). Placements with
q0 < ``--min_q0`` (70 deg) are not run: below q0 + 5 = 180 - 2 atan(1.3) there is no two-contact equilibrium at mu 1.3
(MuJoCo-Warp passes only q0 >= 85). Writes ``logs/study3/newton_compliant/<run>.json``; ``analyze`` writes
``report/KiT/study3/data/newton_compliant_pad.json`` (Table I pairs and gates of ``paper-rss/figures/table_signed.py``).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import common  # noqa: E402
from common import HAND_DIR, HANDS, MCP_X_M  # noqa: E402

OUT = common.SIM_ROOT / "logs" / "study3" / "newton_compliant"
DATA = common.REPO_ROOT / "report" / "KiT" / "study3" / "data" / "newton_compliant_pad.json"
GRASPS_JSON = common.REPO_ROOT / "design" / "output" / "sim" / "study3" / "two_pad_grasps.json"
S2 = math.sqrt(0.5)
DIRECTIONS = {"+x": (1.0, 0.0), "+x-z": (S2, -S2), "-z": (0.0, -1.0), "-x": (-1.0, 0.0)}  # proximal-face frame
SHARE = 3.0  # fingers in two_pad_wrench; this scene carries one finger's share
LENGTH_M, MASS_KG = 0.07 / SHARE, 0.05 / SHARE
RATE_N_S, MAX_FORCE_N = 2.0 / SHARE, 80.0 / SHARE
K_Q, D_Q, DELTA_DEG = 5.0, 0.08, 5.0
DT_CONTROL = 1.0 / 30.0
SLIP_MM_S = (5.0, 10.0, 20.0)
PRIMARY = 1
LOSS_N, COLLAPSE_MM = 0.2 / SHARE, 5.0
GATE_N, GATE_SPEED_MM_S, GATE_SPIN_RAD_S, GATE_ANGLE_DEG = 0.2, 2.0, 0.1, 2.0
GATE_LOOP_MM, GATE_PEN_MM, GATE_MIN_J = 1.0, 0.5, 0.0
FINGER = "middle"
SIDES = ("proximal", "distal")

# LUMO-Framework's validated silicone for SolverVBD (lumo/fingertip/mechanical_param.py SOLARIS_MECHANICS: Smooth-On
# Solaris, mu from the 100 % modulus, nu ~ 0.495, damping 10 Pa s) and its validated VBD contact
# (lumo/optimization/evaluator.py: 3e4 N/m, 0.282 N s/m, margin 0.1 mm, 10 iterations, full-surface rigid-soft contact)
MU_LAME, LAMBDA_LAME, RHO_PAD, DAMP_PA_S = 9.85e4, 9.75e6, 990.0, 10.0
TET_DAMP = [DAMP_PA_S]  # --tet_damp overrides
E_PA = MU_LAME * (3.0 * LAMBDA_LAME + 2.0 * MU_LAME) / (LAMBDA_LAME + MU_LAME)
NU = LAMBDA_LAME / (2.0 * (LAMBDA_LAME + MU_LAME))
CELL_LEN_M, CELL_THK_M, CELLS_WIDTH = 1.25e-3, 1.75e-3, 4
PARTICLE_RADIUS_M = 0.0  # LUMO: surface triangles carry the contact (VBD full-surface); XPBD: vertex points
TOUCH_BAND_M = 0.1e-3  # = the contact margin
HANDS_TABLE = {"O": "O", "CoDe": "mrmid_free", "Skeleton": "conv_e25", "Coverage": "U"}


# ----------------------------------------------------------------------------------------------------------------- hand
def hand_json(hand: str) -> Path:
    if hand in HANDS:
        return HANDS[hand]
    return HAND_DIR / f"cfl_q120_h3to7_{hand}.json"


def hand_usd(desc_path: Path) -> Path:
    from code_isaaclab.assets.builders import write_usd
    from code_isaaclab.assets.description import Description
    from code_isaaclab.contact_interface import FLAT

    pkg = Path(__import__("code_isaaclab").__file__).resolve().parent
    digest = hashlib.sha256(desc_path.read_bytes())
    for name in ("assets/builders.py", "contact_interface.py", "assets/description.py"):
        digest.update((pkg / name).read_bytes())
    path = OUT / "assets" / f"{desc_path.stem}_flat_{digest.hexdigest()[:12]}.usda"
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp.usda")
        write_usd(Description.load(desc_path), tmp, loop="ball", colliders=True, pad_profile=FLAT)
        tmp.rename(path)
    return path


def pad_box(desc: dict, side: str) -> dict:
    return next(b for body in desc["bodies"] for b in (body.get("boxes") or []) if b["name"] == f"{FINGER}_{side}_pad")


def face_z(desc: dict) -> float:
    """The proximal contact face's height in the description frame (the pad's local +y is world -z)."""
    box = pad_box(desc, "proximal")
    return float(box["center"][2]) - float(box["half_extents"][1])


class FourBar:
    """The middle finger's exported table: flexion q <-> servo joint theta, and dtheta/dq (FlexionTables' rules)."""

    def __init__(self, desc: dict):
        raw = desc["four_bar"][FINGER]
        q = np.radians(np.asarray(raw["pip_deg"], float))
        th = np.radians(np.asarray(raw["ap_deg"], float))
        o = np.argsort(q)
        self.q, self.th = q[o], th[o]
        r = np.empty_like(q)
        r[1:-1] = (self.th[2:] - self.th[:-2]) / (self.q[2:] - self.q[:-2])
        r[0] = (self.th[1] - self.th[0]) / (self.q[1] - self.q[0])
        r[-1] = (self.th[-1] - self.th[-2]) / (self.q[-1] - self.q[-2])
        self.r = r

    def servo(self, q):
        return np.interp(q, self.q, self.th)

    def flexion(self, th):
        xp, fp = (self.th, self.q) if self.th[0] < self.th[-1] else (self.th[::-1], self.q[::-1])
        return np.interp(th, xp, fp)

    def ratio(self, q):
        return np.interp(q, self.q, self.r)


# -------------------------------------------------------------------------------------------------------------- kernels
def make_kernels():
    import warp as wp

    @wp.func
    def cofactor(F: wp.mat33):
        c0 = wp.cross(wp.vec3(F[0, 1], F[1, 1], F[2, 1]), wp.vec3(F[0, 2], F[1, 2], F[2, 2]))
        c1 = wp.cross(wp.vec3(F[0, 2], F[1, 2], F[2, 2]), wp.vec3(F[0, 0], F[1, 0], F[2, 0]))
        c2 = wp.cross(wp.vec3(F[0, 0], F[1, 0], F[2, 0]), wp.vec3(F[0, 1], F[1, 1], F[2, 1]))
        return wp.matrix_from_cols(c0, c1, c2)

    @wp.kernel
    def attach(idx: wp.array[int], body: wp.array[int], local: wp.array[wp.vec3], body_q: wp.array[wp.transform],
               q: wp.array[wp.vec3], qd: wp.array[wp.vec3]):
        t = wp.tid()
        i = idx[t]
        q[i] = wp.transform_point(body_q[body[t]], local[t])
        qd[i] = wp.vec3(0.0)

    @wp.kernel
    def nodal_reaction(x: wp.array[wp.vec3], tets: wp.array2d[int], dm_inv: wp.array[wp.mat33],
                       mat: wp.array2d[float], act: wp.array[float], kin_body: wp.array[int], kin_pad: wp.array[int],
                       mode: int, body_q: wp.array[wp.transform], body_com: wp.array[wp.vec3], apply: int,
                       body_f: wp.array[wp.spatial_vector], pad_force: wp.array[wp.vec3], min_j: wp.array[float],
                       tet_pad: wp.array[int]):
        """The pad elements' forces on the kinematic (mounting) nodes: -dE/dx of the solver's element energy;
        mode 0: VBD stable Neo-Hookean (mu F + (lambda+mu)(J - alpha) cof F), mode 1: Newton-XPBD's constraints
        (mu (tr F^T F - 3) 2F + lambda (J - 1 + a) cof F). Adds them to the phalanx wrench (apply) and the pad sum."""
        t = wp.tid()
        i0 = tets[t, 0]
        i1 = tets[t, 1]
        i2 = tets[t, 2]
        i3 = tets[t, 3]
        Dm = dm_inv[t]
        vol = 1.0 / (wp.determinant(Dm) * 6.0)
        F = wp.matrix_from_cols(x[i1] - x[i0], x[i2] - x[i0], x[i3] - x[i0]) * Dm
        J = wp.determinant(F)
        wp.atomic_min(min_j, tet_pad[t], J)
        if kin_body[i0] < 0 and kin_body[i1] < 0 and kin_body[i2] < 0 and kin_body[i3] < 0:
            return
        mu = mat[t, 0]
        lam = mat[t, 1]
        C = cofactor(F)
        P = wp.mat33(0.0)
        if mode == 0:
            lnh = lam + mu
            P = mu * F + lnh * (J - (1.0 + mu / lnh)) * C
        else:
            tr = wp.ddot(F, F)
            P = mu * (tr - 3.0) * 2.0 * F + lam * (J - 1.0 + act[t]) * C
        H = vol * P * wp.transpose(Dm)
        g1 = wp.vec3(H[0, 0], H[1, 0], H[2, 0])
        g2 = wp.vec3(H[0, 1], H[1, 1], H[2, 1])
        g3 = wp.vec3(H[0, 2], H[1, 2], H[2, 2])
        g0 = -(g1 + g2 + g3)
        for k in range(4):
            i = i0
            g = g0
            if k == 1:
                i = i1
                g = g1
            elif k == 2:
                i = i2
                g = g2
            elif k == 3:
                i = i3
                g = g3
            b = kin_body[i]
            if b >= 0:
                f = -g
                wp.atomic_add(pad_force, kin_pad[i], f)
                if apply == 1:
                    com = wp.transform_point(body_q[b], body_com[b])
                    wp.atomic_add(body_f, b, wp.spatial_vector(f, wp.cross(x[i] - com, f)))

    @wp.kernel
    def apply_load(cyl: wp.array[int], load: wp.array[wp.vec3], body_f: wp.array[wp.spatial_vector]):
        w = wp.tid()
        wp.atomic_add(body_f, cyl[w], wp.spatial_vector(load[w], wp.vec3(0.0)))

    @wp.kernel
    def contact_stats(x: wp.array[wp.vec3], v: wp.array[wp.vec3], pad_of: wp.array[int], world_of: wp.array[int],
                      cyl: wp.array[int], body_q: wp.array[wp.transform], body_qd: wp.array[wp.spatial_vector],
                      body_com: wp.array[wp.vec3], rho: float, half_len: float, r_p: float, band: float,
                      count: wp.array[float], centroid: wp.array[wp.vec3], vt: wp.array[wp.vec3],
                      pen: wp.array[float]):
        i = wp.tid()
        p = pad_of[i]
        if p < 0:
            return
        b = cyl[world_of[i]]
        X = body_q[b]
        xl = wp.transform_point(wp.transform_inverse(X), x[i])
        d = wp.sqrt(xl[0] * xl[0] + xl[2] * xl[2])
        if wp.abs(xl[1]) > half_len:
            return
        gap = d - rho - r_p
        if gap > band:
            return
        wp.atomic_max(pen, p, -gap)
        nl = wp.vec3(xl[0], 0.0, xl[2]) / wp.max(d, 1e-9)
        n = wp.transform_vector(X, nl)
        c = wp.transform_point(X, body_com[b])
        qd = body_qd[b]
        vc = wp.spatial_top(qd) + wp.cross(wp.spatial_bottom(qd), x[i] - c)
        rel = v[i] - vc
        rel = rel - wp.dot(rel, n) * n
        wp.atomic_add(count, p, 1.0)
        wp.atomic_add(centroid, p, x[i])
        wp.atomic_add(vt, p, rel)

    @wp.kernel
    def cyl_damp(cyl: wp.array[int], body_qd: wp.array[wp.spatial_vector], c_lin: float, c_spin: float,
                 body_f: wp.array[wp.spatial_vector]):
        """the planar joint's residual damping of two_pad_wrench after release (x, z slides and spin about y)"""
        w = cyl[wp.tid()]
        v = wp.spatial_top(body_qd[w])
        om = wp.spatial_bottom(body_qd[w])
        wp.atomic_add(body_f, w, wp.spatial_vector(wp.vec3(-c_lin * v[0], 0.0, -c_lin * v[2]),
                                                   wp.vec3(0.0, -c_spin * om[1], 0.0)))

    @wp.kernel
    def pose_bodies(idx: wp.array[int], pose: wp.array[wp.transform], q0: wp.array[wp.transform],
                    qd0: wp.array[wp.spatial_vector], q1: wp.array[wp.transform], qd1: wp.array[wp.spatial_vector]):
        t = wp.tid()
        b = idx[t]
        q0[b] = pose[t]
        q1[b] = pose[t]
        qd0[b] = wp.spatial_vector()
        qd1[b] = wp.spatial_vector()

    @wp.kernel
    def blend(f: wp.array[wp.spatial_vector], avg: wp.array[wp.spatial_vector], beta: float):
        b = wp.tid()
        a = avg[b] + beta * (f[b] - avg[b])
        avg[b] = a
        f[b] = a

    return {"attach": attach, "reaction": nodal_reaction, "load": apply_load, "stats": contact_stats, "blend": blend, "pose": pose_bodies, "damp": cyl_damp}


# ---------------------------------------------------------------------------------------------------------------- scene
def soft_pad(builder, box: dict, kin_layers: int = 1):
    """A tetrahedral grid filling ``box`` (description frame at q = 0); returns (particle range, mounting particle
    indices, contact-face particle indices)."""
    import warp as wp

    L, t_box, W = (2.0 * float(h) for h in box["half_extents"])
    t = t_box - PARTICLE_RADIUS_M  # the contact-face particles' spheres end on the box's contact face
    nx = max(2, round(L / CELL_LEN_M))
    ny = max(2, round(t / CELL_THK_M))
    nz = CELLS_WIDTH
    qw, qx, qy, qz = box["quat_wxyz"]
    rot = wp.quat(qx, qy, qz, qw)
    corner = np.asarray(box["center"], float) + np.asarray(wp.quat_rotate(rot, wp.vec3(-L / 2, -t_box / 2, -W / 2)))
    start = builder.particle_count
    builder.add_soft_grid(pos=wp.vec3(*corner), rot=rot, vel=wp.vec3(0.0), dim_x=nx, dim_y=ny, dim_z=nz,
                          cell_x=L / nx, cell_y=t / ny, cell_z=W / nz, density=RHO_PAD, k_mu=MU_LAME,
                          k_lambda=LAMBDA_LAME, k_damp=TET_DAMP[0], add_surface_mesh_edges=True,
                          particle_radius=PARTICLE_RADIUS_M)
    end = builder.particle_count

    def gid(x, y, z):
        return start + (nx + 1) * (ny + 1) * z + (nx + 1) * y + x

    mount = [gid(x, y, z) for z in range(nz + 1) for y in range(kin_layers) for x in range(nx + 1)]
    face = [gid(x, ny, z) for z in range(nz + 1) for x in range(nx + 1)]
    return (start, end), mount, face, (nx, ny, nz)


def build_template(desc: dict, usd: Path, rho: float, args):
    import newton
    import warp as wp
    from newton import JointTargetMode, ModelBuilder, ShapeFlags

    tb = ModelBuilder(gravity=0.0)
    tb.add_usd(str(usd))
    keep_particles = ~int(ShapeFlags.COLLIDE_PARTICLES)
    for s in range(tb.shape_count):
        label = tb.shape_label[s]
        b = tb.shape_body[s]
        body = tb.body_label[b] if b >= 0 else ""
        f = int(tb.shape_flags[s]) & keep_particles
        off = label.endswith(f"{FINGER}_proximal_pad") or label.endswith(f"{FINGER}_distal_pad") or not (
            body.endswith("/palm") or f"/{FINGER}_" in body)
        if off:
            f &= ~int(ShapeFlags.COLLIDE_SHAPES)
        tb.shape_flags[s] = f
    servo = desc["servo"]
    kp = float(servo["stall_torque_nm"]) * float(servo["duty_per_rad"])
    kd = float(servo["stall_torque_nm"]) / float(servo["no_load_speed_rad_s"])
    armature = float(servo["armature_kg_m2"]) if args.armature is None else args.armature
    for k in range(tb.joint_count):
        q0 = tb.joint_qd_start[k]
        for dof in range(q0, q0 + sum(tb.joint_dof_dim[k])):
            tb.joint_armature[dof] = 0.0  # neither VBD nor XPBD supports it: emulated below as body inertia
            if int(tb.joint_target_mode[dof]) == int(JointTargetMode.POSITION):
                tb.joint_target_ke[dof] = kp
                tb.joint_target_kd[dof] = kd
                tb.joint_target_q[dof] = 0.0
                # the servo's reflected rotor inertia (the export's armature, which MuJoCo-Warp uses) about the
                # joint axis, added to the child body's inertia
                c = tb.joint_child[k]
                xc = tb.joint_X_c[k]
                a = np.asarray(wp.quat_rotate(wp.transform_get_rotation(xc), wp.vec3(*tb.joint_axis[dof])), float)
                I = np.asarray(tb.body_inertia[c], float).reshape(3, 3) + armature * np.outer(a, a)
                tb.body_inertia[c] = wp.mat33(*I.flatten())
                tb.body_inv_inertia[c] = wp.mat33(*np.linalg.inv(I).flatten())

    # the cylinder: planar D6 joint (x, z slides, spin about y) at the proximal face above the MCP axis
    p0 = wp.vec3(MCP_X_M, -0.025, face_z(desc))
    cfg = ModelBuilder.ShapeConfig(mu=1.0, ke=args.rigid_ke, kd=args.rigid_kd, density=MASS_KG / (math.pi * rho * rho * LENGTH_M))
    # a free body (VBD particle contacts do not act on a D6-jointed link); static while held, see run()
    cfg = ModelBuilder.ShapeConfig(mu=1.0, ke=args.soft_ke, kd=args.soft_kd,
                                   density=MASS_KG / (math.pi * rho * rho * LENGTH_M))
    cyl = tb.add_body(xform=wp.transform(p0, wp.quat_identity()), label="cylinder")
    tb.add_shape_cylinder(cyl, xform=wp.transform(wp.vec3(0.0), wp.quat_from_axis_angle(wp.vec3(1.0, 0.0, 0.0), -math.pi / 2)),
                          radius=rho, half_height=LENGTH_M / 2, cfg=cfg, label="cylinder_shape")
    for s_ in range(tb.shape_count - 1):  # only the soft pads touch the cylinder
        tb.shape_flags[s_] = int(tb.shape_flags[s_]) & ~int(ShapeFlags.COLLIDE_SHAPES)

    pads = {}
    for side in SIDES:
        prange, mount, face, dims = soft_pad(tb, pad_box(desc, side))
        if args.coupling == "kinematic":
            for i in mount:
                tb.particle_mass[i] = 0.0
        pads[side] = {"range": prange, "mount": mount, "face": face, "dims": dims}
    if args.coupling == "admm":  # Newton's supported body-particle attachment (experimental SolverCoupledADMM)
        from newton.solvers.experimental.coupled import SolverCoupledADMM

        names = [lab.split("/")[-1] for lab in tb.body_label]
        for side in SIDES:
            b = names.index(f"{FINGER}_{side}")
            inv = wp.transform_inverse(wp.transform(*tb.body_q[b]) if not isinstance(tb.body_q[b], wp.transform)
                                       else tb.body_q[b])
            for i in pads[side]["mount"]:
                SolverCoupledADMM.add_body_particle_attachment(
                    tb, b, i, body_point=wp.transform_point(inv, wp.vec3(*tb.particle_q[i])),
                    stiffness=args.attach_ke, damping=args.attach_kd)
    return tb, pads


def build(desc: dict, usd: Path, envs: list, rho: float, args):
    import newton
    import warp as wp

    tb, pads = build_template(desc, usd, rho, args)
    nb, npart, ntet, nj = tb.body_count, tb.particle_count, tb.tet_count, tb.joint_count
    body_names = [lab.split("/")[-1] for lab in tb.body_label]
    joint_names = [lab.split("/")[-1] for lab in tb.joint_label]
    ib = {n: body_names.index(n) for n in (f"{FINGER}_proximal", f"{FINGER}_distal", f"{FINGER}_servo_link", "cylinder")}
    loops = [k for k in range(nj) if tb.joint_articulation[k] < 0]
    j_cyl = next(k for k in range(nj) if tb.joint_child[k] == ib["cylinder"])
    j_pip = joint_names.index(f"{FINGER}_pip_servo")
    dof_pip = tb.joint_qd_start[j_pip]
    q_cyl = tb.joint_q_start[j_cyl]
    dof_cyl = tb.joint_qd_start[j_cyl]
    # body-local coordinates of the mounting particles at q = 0
    X = {s: tb.body_q[ib[f"{FINGER}_{s}"]] for s in SIDES}
    att = []
    for k, side in enumerate(SIDES):
        Xb = wp.transform(*X[side]) if not isinstance(X[side], wp.transform) else X[side]
        inv = wp.transform_inverse(Xb)
        for i in pads[side]["mount"]:
            att.append((i, ib[f"{FINGER}_{side}"], k, np.asarray(wp.transform_point(inv, wp.vec3(*tb.particle_q[i])))))
    tet_side = np.full(ntet, -1, int)
    for k, side in enumerate(SIDES):
        a, b = pads[side]["range"]
        for t in range(ntet):
            if a <= tb.tet_indices[t][0] < b:
                tet_side[t] = k

    builder = newton.ModelBuilder(gravity=0.0)
    builder.replicate(tb, len(envs))
    if args.solver == "vbd":
        builder.color()
    model = builder.finalize()
    n = len(envs)
    assert model.body_count == n * nb and model.particle_count == n * npart and model.tet_count == n * ntet
    pw = model.particle_world.numpy()
    assert (pw == np.repeat(np.arange(n), npart)).all()

    # per-world placement: cylinder joint coordinates and the PIP command
    jq = model.joint_q.numpy()
    for w, (g, _) in enumerate(envs):
        jq[w * tb.joint_coord_count + q_cyl: w * tb.joint_coord_count + q_cyl + 7] = (
            MCP_X_M + g["x_c_mm"] * 1e-3, -0.025, face_z(desc) - rho, 0.0, 0.0, 0.0, 1.0)
    model.joint_q.assign(jq)
    newton.eval_fk(model, model.joint_q, model.joint_qd, model)
    # drive targets are per coordinate (joint_target_q_start), gains per DoF (joint_qd_start)
    tqs = model.joint_target_q_start.numpy()
    ntq = model.joint_target_q.shape[0] // n
    tq_pip, tq_cyl = int(tqs[j_pip]), int(tqs[j_cyl])
    assert int(tqs[nj + j_pip]) == ntq + tq_pip if n > 1 else True
    bq_ = model.body_q.numpy()
    hold_pose = wp.array(bq_[np.arange(n) * nb + ib["cylinder"]].astype(np.float32), dtype=wp.transform, device=model.device)

    a_idx = np.array([w * npart + i for w in range(n) for i, _, _, _ in att], np.int32)
    a_body = np.array([w * nb + b for w in range(n) for _, b, _, _ in att], np.int32)
    a_local = np.array([loc for _ in range(n) for _, _, _, loc in att], np.float32)
    kin_body = np.full(model.particle_count, -1, np.int32)
    kin_pad = np.full(model.particle_count, -1, np.int32)
    kin_body[a_idx] = a_body
    kin_pad[a_idx] = np.array([w * 2 + k for w in range(n) for _, _, k, _ in att], np.int32)
    pad_of = np.full(model.particle_count, -1, np.int32)
    for w in range(n):
        for k, side in enumerate(SIDES):
            a, b = pads[side]["range"]
            pad_of[w * npart + a: w * npart + b] = w * 2 + k
    pad_of[a_idx] = -1
    tet_pad = np.array([w * 2 + tet_side[t] if tet_side[t] >= 0 else 2 * n for w in range(n) for t in range(ntet)],
                       np.int32)
    dev = model.device
    info = {
        "nb": nb, "npart": npart, "ntet": ntet, "nj": nj, "n": n, "ib": ib, "loops": loops, "dof_pip": dof_pip,
        "dof_cyl": dof_cyl, "ndof": tb.joint_dof_count, "j_cyl": j_cyl, "hold_pose": hold_pose, "tq_pip": tq_pip, "tq_cyl": tq_cyl, "ntq": ntq, "pads": {s: {"dims": pads[s]["dims"]} for s in SIDES},
        "a_idx": wp.array(a_idx, dtype=int, device=dev), "a_body": wp.array(a_body, dtype=int, device=dev),
        "a_local": wp.array(a_local, dtype=wp.vec3, device=dev),
        "kin_body": wp.array(kin_body, dtype=int, device=dev), "kin_pad": wp.array(kin_pad, dtype=int, device=dev),
        "pad_of": wp.array(pad_of, dtype=int, device=dev), "tet_pad": wp.array(tet_pad, dtype=int, device=dev),
        "cyl": wp.array(np.arange(n, dtype=np.int32) * nb + ib["cylinder"], dtype=int, device=dev),
    }
    return model, info


class FingerFK:
    """The middle finger posed from its own closure table at flexion q (position hold): proximal at the MCP's zero,
    the servo link turned by ap(q) about the PIP servo axis, the distal by b(q) about joint B; exact against the
    driver side (loop residual below 1e-6 mm over the table)."""

    def __init__(self, desc: dict):
        raw = desc["four_bar"][FINGER]
        o = np.argsort(raw["pip_deg"])
        self.q = np.radians(np.asarray(raw["pip_deg"], float)[o])
        self.ap = np.radians(np.asarray(raw["ap_deg"], float)[o])
        self.b = np.radians(np.asarray(raw["b_deg"], float)[o])
        self.a = np.radians(np.asarray(raw["a_deg"], float)[o])
        J = {j["name"]: np.asarray(j["anchor"], float) for j in desc["joints"]}
        self.As, self.Ab, self.Aa = J[f"{FINGER}_pip_servo"], J[f"{FINGER}_b"], J[f"{FINGER}_a"]
        self.P = np.asarray(next(lp for lp in desc["loops"] if lp["name"] == f"{FINGER}_bp")["anchor"], float)

    @staticmethod
    def Ry(t):
        c, s_ = np.cos(t), np.sin(t)
        return np.array([[c, 0.0, s_], [0.0, 1.0, 0.0], [-s_, 0.0, c]])

    def distal(self, q: float):
        ap, b = np.interp(q, self.q, self.ap), np.interp(q, self.q, self.b)
        R = self.Ry(ap + b)
        t = self.As + self.Ry(ap) @ (self.Ab - self.As) - R @ self.Ab
        return R, t

    def loop_residual_mm(self, q: float) -> float:
        R, t = self.distal(q)
        a = np.interp(q, self.q, self.a)
        return 1e3 * float(np.linalg.norm(R @ self.P + t - (self.Aa + self.Ry(a) @ (self.P - self.Aa))))


def matrix_to_quat(R: np.ndarray) -> np.ndarray:
    """(3, 3) -> xyzw (rotations about y only here, so the trace is never near -1)."""
    w = 0.5 * math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2]))
    return np.array([(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w])


def build_kinematic(desc: dict, envs: list, rho: float, args):
    """One world: the middle finger's proximal and distal phalanges as kinematic bodies (their capsules collide with
    the cylinder), the two soft pads bonded to them (mounting layer reset to the phalanx pose on both state buffers
    every substep, LUMO-Framework's fixed boundary), the cylinder on its planar D6 joint."""
    import newton
    import warp as wp
    from newton import JointTargetMode, ModelBuilder

    tb = ModelBuilder(gravity=0.0)
    rigid = ModelBuilder.ShapeConfig(mu=1.0, ke=args.rigid_ke, kd=args.rigid_kd, has_particle_collision=False,
                                     has_shape_collision=False)  # only the pads touch the cylinder
    ib = {}
    for side in SIDES:
        b = tb.add_body(xform=wp.transform_identity(), mass=0.0, label=f"{FINGER}_{side}")
        ib[f"{FINGER}_{side}"] = b
        cap = next(x for x in desc["bodies"] if x["name"] == f"{FINGER}_{side}")["capsule"]
        p0, p1 = np.asarray(cap["start"], float), np.asarray(cap["end"], float)
        axis = (p1 - p0) / np.linalg.norm(p1 - p0)
        rot = wp.quat_between_vectors(wp.vec3(0.0, 0.0, 1.0), wp.vec3(*axis))
        tb.add_shape_capsule(b, xform=wp.transform(wp.vec3(*(0.5 * (p0 + p1))), rot), radius=float(cap["radius"]),
                             half_height=0.5 * float(np.linalg.norm(p1 - p0)), cfg=rigid, label=f"{FINGER}_{side}_capsule")
    p0 = wp.vec3(MCP_X_M, -0.025, face_z(desc))
    cfg = ModelBuilder.ShapeConfig(mu=1.0, ke=args.soft_ke, kd=args.soft_kd,
                                   density=MASS_KG / (math.pi * rho * rho * LENGTH_M))
    # a free body: SolverVBD's particle contacts do not act on a D6-jointed link (it passes through a pad under 20 N,
    # scratch test), so the plane is kept by symmetry and the hold is kinematic (pose reset on both buffers)
    cyl = tb.add_body(xform=wp.transform(p0, wp.quat_identity()), label="cylinder")
    tb.add_shape_cylinder(cyl, xform=wp.transform(wp.vec3(0.0), wp.quat_from_axis_angle(wp.vec3(1.0, 0.0, 0.0), -math.pi / 2)),
                          radius=rho, half_height=LENGTH_M / 2, cfg=cfg, label="cylinder_shape")
    ib["cylinder"] = cyl
    pads, att = {}, []
    for k, side in enumerate(SIDES):
        prange, mount, face, dims = soft_pad(tb, pad_box(desc, side))
        for i in mount:
            tb.particle_mass[i] = 0.0
            att.append((i, ib[f"{FINGER}_{side}"], k, np.asarray(tb.particle_q[i], float)))
        pads[side] = {"range": prange, "mount": mount, "dims": dims}
    nb, npart, ntet, nj = tb.body_count, tb.particle_count, tb.tet_count, tb.joint_count
    tet_side = np.full(ntet, -1, int)
    for k, side in enumerate(SIDES):
        a, b_ = pads[side]["range"]
        tet_side[[t for t in range(ntet) if a <= tb.tet_indices[t][0] < b_]] = k

    builder = newton.ModelBuilder(gravity=0.0)
    builder.replicate(tb, len(envs))
    if args.solver == "vbd":
        builder.color()
    model = builder.finalize()
    n = len(envs)
    assert model.body_count == n * nb and model.particle_count == n * npart and model.tet_count == n * ntet
    assert (model.particle_world.numpy() == np.repeat(np.arange(n), npart)).all()
    bq = model.body_q.numpy()
    for w, (g, _) in enumerate(envs):
        bq[w * nb + cyl, :3] = (MCP_X_M + g["x_c_mm"] * 1e-3, -0.025, face_z(desc) - rho)
    model.body_q.assign(bq)
    hold_pose = wp.array(bq[np.arange(n) * nb + cyl].astype(np.float32), dtype=wp.transform, device=model.device)
    a_idx = np.array([w * npart + i for w in range(n) for i, _, _, _ in att], np.int32)
    a_body = np.array([w * nb + b for w in range(n) for _, b, _, _ in att], np.int32)
    a_local = np.array([loc for _ in range(n) for _, _, _, loc in att], np.float32)
    kin_body = np.full(model.particle_count, -1, np.int32)
    kin_pad = np.full(model.particle_count, -1, np.int32)
    kin_body[a_idx] = a_body
    kin_pad[a_idx] = np.array([w * 2 + k for w in range(n) for _, _, k, _ in att], np.int32)
    pad_of = np.full(model.particle_count, -1, np.int32)
    for w in range(n):
        for k, side in enumerate(SIDES):
            a, b_ = pads[side]["range"]
            pad_of[w * npart + a: w * npart + b_] = w * 2 + k
    pad_of[a_idx] = -1
    tet_pad = np.array([w * 2 + tet_side[t] if tet_side[t] >= 0 else 2 * n for w in range(n) for t in range(ntet)], np.int32)
    dev = model.device
    info = {
        "nb": nb, "npart": npart, "ntet": ntet, "nj": nj, "n": n, "ib": ib, "loops": [], "hold_pose": hold_pose,
        "ndof": tb.joint_dof_count,
        "pads": {s_: {"dims": pads[s_]["dims"]} for s_ in SIDES},
        "a_idx": wp.array(a_idx, dtype=int, device=dev), "a_body": wp.array(a_body, dtype=int, device=dev),
        "a_local": wp.array(a_local, dtype=wp.vec3, device=dev),
        "kin_body": wp.array(kin_body, dtype=int, device=dev), "kin_pad": wp.array(kin_pad, dtype=int, device=dev),
        "pad_of": wp.array(pad_of, dtype=int, device=dev), "tet_pad": wp.array(tet_pad, dtype=int, device=dev),
        "cyl": wp.array(np.arange(n, dtype=np.int32) * nb + ib["cylinder"], dtype=int, device=dev),
        "finger_bodies": np.array([[w * nb + ib[f"{FINGER}_{s_}"] for s_ in SIDES] for w in range(n)]),
    }
    return model, info


def make_solver(model, args, info=None):
    import newton

    if getattr(args, "coupling", "kinematic") == "admm" and info is not None and getattr(args, "finger", "dynamic") == "dynamic":
        from newton.solvers.experimental.coupled import SolverCoupled, SolverCoupledADMM

        n, nb, nj = info["n"], info["nb"], info["nj"]
        cyl_b = [w * nb + info["ib"]["cylinder"] for w in range(n)]
        cyl_j = [w * nj + info["j_cyl"] for w in range(n)]
        hand_b = [b for b in range(model.body_count) if b not in set(cyl_b)]
        hand_j = [j for j in range(model.joint_count) if j not in set(cyl_j)]
        if args.solver == "vbd":
            model.soft_contact_mu = args.mu ** 2

            def factory(v):
                return newton.solvers.SolverVBD(v, iterations=args.iterations, rigid_compliant_alm=True,
                                                rigid_joint_linear_ke=args.joint_ke,
                                                rigid_joint_angular_ke=args.joint_ke,
                                                rigid_body_particle_contact_buffer_size=512)
        else:
            model.soft_contact_mu = 2.0 * args.mu - 1.0

            def factory(v):
                return newton.solvers.SolverXPBD(v, iterations=args.iterations)
        return SolverCoupledADMM(
            model=model,
            entries=[SolverCoupled.Entry(name="hand", solver=factory, bodies=hand_b, joints=hand_j),
                     SolverCoupled.Entry(name="soft", solver=factory, bodies=cyl_b, joints=cyl_j,
                                         particles=list(range(model.particle_count)))],
            coupling=SolverCoupledADMM.Config(iterations=args.admm_iterations, rho=args.admm_rho, gamma=args.admm_gamma,
                                              baumgarte=args.admm_baumgarte))

    if args.solver == "vbd":
        model.soft_contact_mu = args.mu ** 2  # sqrt(mu_p * 1)
        return newton.solvers.SolverVBD(model, iterations=args.iterations, rigid_compliant_alm=True,
                                        rigid_joint_linear_ke=args.joint_ke, rigid_joint_angular_ke=args.joint_ke,
                                        rigid_body_particle_contact_buffer_size=512,
                                        friction_epsilon=getattr(args, "friction_eps", 1e-2))
    model.soft_contact_mu = 2.0 * args.mu - 1.0  # (mu_p + 1) / 2
    # the soft-body pass is a Jacobi sweep: at the default relaxation (0.9) a pad with fixed nodes diverges at rest
    return newton.solvers.SolverXPBD(model, iterations=args.iterations, soft_body_relaxation=args.xpbd_relax)


def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    """(..., 4) xyzw -> (..., 3, 3)."""
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def rot_y(Ra: np.ndarray, Rb: np.ndarray) -> np.ndarray:
    """Rotation of b relative to a about the hand y axis [rad] (both (n, 3, 3))."""
    Rr = np.einsum("nji,njk->nik", Ra, Rb)
    return np.arctan2(Rr[:, 0, 2], Rr[:, 0, 0])


# ------------------------------------------------------------------------------------------------------------------ run
def run(args) -> int:
    import newton
    import warp as wp

    wp.config.quiet = True
    desc_path = hand_json(args.hand)
    desc = json.loads(desc_path.read_text())
    kf = args.finger == "kinematic"
    usd = None if kf else hand_usd(desc_path)
    rho = args.radius_mm * 1e-3
    placements = [g for g in json.loads(GRASPS_JSON.read_text())["grasps"] if g["rho_mm"] == args.radius_mm]
    placements = [g for g in placements if g["q0_deg"] >= args.min_q0][: args.only]
    envs = [(g, d) for g in placements for d in DIRECTIONS]
    if args.directions:
        envs = [(g, d) for g, d in envs if d in args.directions]
    t_build = time.perf_counter()
    model, info = build_kinematic(desc, envs, rho, args) if kf else build(desc, usd, envs, rho, args)
    model.soft_contact_ke = args.soft_ke
    model.soft_contact_kd = args.soft_kd
    solver = make_solver(model, args, info)
    K = make_kernels()
    n, nb = info["n"], info["nb"]
    fb = FourBar(desc)
    ffk = FingerFK(desc)
    pipeline = newton.CollisionPipeline(model, broad_phase="nxn", soft_contact_gap=args.soft_margin,
                                        enable_rigid_soft_full_surface_contact=(args.solver == "vbd" and args.full_surface))
    fin_idx = wp.array(info["finger_bodies"].reshape(-1).astype(np.int32), dtype=int, device=model.device) if kf else None
    fin_pose = wp.zeros(2 * info["n"], dtype=wp.transform, device=model.device) if kf else None
    contacts = pipeline.contacts()
    s0, s1, control = model.state(), model.state(), model.control()
    dev = model.device
    load_vec = wp.zeros(n, dtype=wp.vec3, device=dev)
    pad_force = wp.zeros(2 * n, dtype=wp.vec3, device=dev)
    min_j = wp.zeros(2 * n + 1, dtype=float, device=dev)
    cnt = wp.zeros(2 * n, dtype=float, device=dev)
    cen = wp.zeros(2 * n, dtype=wp.vec3, device=dev)
    vt = wp.zeros(2 * n, dtype=wp.vec3, device=dev)
    pen = wp.zeros(2 * n, dtype=float, device=dev)
    mode = 0 if args.solver == "vbd" else 1
    body_f_avg = wp.zeros(model.body_count, dtype=wp.spatial_vector, device=dev)
    sub = args.substeps
    dt = DT_CONTROL / sub
    ndof = info["ndof"]
    pip_dofs = None if kf else np.arange(n) * ndof + info["dof_pip"]
    cyl_dofs = None if kf else (np.arange(n) * ndof + info["dof_cyl"])[:, None] + np.arange(3)
    pip_tq = None if kf else np.arange(n) * info["ntq"] + info["tq_pip"]
    cyl_tq = None if kf else (np.arange(n) * info["ntq"] + info["tq_cyl"])[:, None] + np.arange(3)
    held = [True]
    cyl_ids = np.arange(n) * nb + info["ib"]["cylinder"]
    inv_m0 = model.body_inv_mass.numpy().copy()
    inv_i0 = model.body_inv_inertia.numpy().copy()

    def set_cyl_static(static: bool, scale: float = 1.0):
        im, ii = inv_m0.copy(), inv_i0.copy()
        if static:
            im[cyl_ids] = 0.0
            ii[cyl_ids] = 0.0
        else:
            im[cyl_ids] *= scale
            ii[cyl_ids] *= scale
            if scale < 1.0:
                for st_ in (s0, s1):
                    qd_ = st_.body_qd.numpy()
                    qd_[cyl_ids] = 0.0
                    st_.body_qd.assign(qd_)
        model.body_inv_mass.assign(im)
        model.body_inv_inertia.assign(ii)
        held[0] = static
        if hasattr(solver, "notify_model_changed"):
            solver.notify_model_changed(newton.ModelFlags.BODY_INERTIAL_PROPERTIES)

    set_cyl_static(True)
    ke = model.joint_target_ke.numpy()
    kd = model.joint_target_kd.numpy()
    target = control.joint_target_q
    tq = target.numpy()
    ib = info["ib"]
    idx = {k: np.arange(n) * nb + v for k, v in ib.items()}
    d_face = np.array([DIRECTIONS[d] for _, d in envs])
    d_world = np.stack((d_face[:, 0], np.zeros(n), d_face[:, 1]), 1)  # description frame: face frame x, z = world x, z
    fz = face_z(desc)
    q_cmd = np.radians(np.array([g["q0_deg"] + DELTA_DEG for g, _ in envs]))
    wall = {"build_s": time.perf_counter() - t_build}

    worst = {"loop_mm": np.zeros(n), "pen_mm": np.zeros(n), "min_j": np.full(n, np.inf), "finite": np.ones(n, bool)}
    frozen = np.zeros(n, bool)  # worlds past F_limit stop updating the run gates

    kin = args.coupling == "kinematic" and not kf

    def substep(load_n: float | np.ndarray):
        nonlocal s0, s1
        if kf:  # LUMO fixed boundary: phalanx poses and bonded layer on both state buffers
            wp.launch(K["pose"], dim=2 * n, inputs=[fin_idx, fin_pose, s0.body_q, s0.body_qd, s1.body_q, s1.body_qd],
                      device=dev)
            for st_ in (s0, s1):
                wp.launch(K["attach"], dim=len(info["a_idx"]), inputs=[info["a_idx"], info["a_body"], info["a_local"],
                                                                       st_.body_q, st_.particle_q, st_.particle_qd], device=dev)
        if held[0]:  # the cylinder is a static body (inverse mass 0) at its placement until release
            wp.launch(K["pose"], dim=n, inputs=[info["cyl"], info["hold_pose"], s0.body_q, s0.body_qd, s1.body_q,
                                                s1.body_qd], device=dev)
        if kin:
            wp.launch(K["attach"], dim=len(info["a_idx"]), inputs=[info["a_idx"], info["a_body"], info["a_local"],
                                                                   s0.body_q, s0.particle_q, s0.particle_qd], device=dev)
        s0.clear_forces()
        pad_force.zero_()
        min_j.fill_(1e9)
        if kin:
            wp.launch(K["reaction"], dim=model.tet_count,
                      inputs=[s0.particle_q, model.tet_indices, model.tet_poses, model.tet_materials, model.tet_activations,
                              info["kin_body"], info["kin_pad"], mode, s0.body_q, model.body_com, 1, s0.body_f, pad_force,
                              min_j, info["tet_pad"]], device=dev)
        if args.react_filter < 1.0:  # exponential average of the phalanx wrenches over substeps
            wp.launch(K["blend"], dim=model.body_count, inputs=[s0.body_f, body_f_avg, args.react_filter], device=dev)
        wp.launch(K["load"], dim=n, inputs=[info["cyl"], load_vec, s0.body_f], device=dev)
        if not held[0]:
            wp.launch(K["damp"], dim=n, inputs=[info["cyl"], s0.body_qd, 0.5 / SHARE, 1e-4 / SHARE, s0.body_f], device=dev)
        pipeline.collide(s0, contacts)
        solver.step(s0, s1, control, contacts, dt)
        s0, s1 = s1, s0
        if args.debug_substeps > 0:
            args.debug_substeps -= 1
            pq = s0.particle_q.numpy()
            bq = s0.body_q.numpy()
            print(f"sub: |pad f| {np.abs(pad_force.numpy()).max():.4g} body_f {np.abs(s0.body_f.numpy()).max():.4g} "
                  f"finite p {np.isfinite(pq).all()} b {np.isfinite(bq).all()} cyl {bq[info['ib']['cylinder'], :3]} "
                  f"soft {int(contacts.soft_contact_count.numpy()[0])}")

    def set_load(f):
        f = np.broadcast_to(np.asarray(f, float), (n,))
        load_vec.assign((f[:, None] * d_world).astype(np.float32))

    def measure() -> dict:
        if kin or kf:
            wp.launch(K["attach"], dim=len(info["a_idx"]), inputs=[info["a_idx"], info["a_body"], info["a_local"],
                                                                   s0.body_q, s0.particle_q, s0.particle_qd], device=dev)
        pad_force.zero_()
        min_j.fill_(1e9)
        for a in (cnt, cen, vt, pen):
            a.zero_()
        pen.fill_(-1.0)
        wp.launch(K["reaction"], dim=model.tet_count,
                  inputs=[s0.particle_q, model.tet_indices, model.tet_poses, model.tet_materials, model.tet_activations,
                          info["kin_body"], info["kin_pad"], mode, s0.body_q, model.body_com, 0, s0.body_f, pad_force,
                          min_j, info["tet_pad"]], device=dev)
        wp.launch(K["stats"], dim=model.particle_count,
                  inputs=[s0.particle_q, s0.particle_qd, info["pad_of"], model.particle_world, info["cyl"], s0.body_q,
                          s0.body_qd, model.body_com, rho, LENGTH_M / 2, PARTICLE_RADIUS_M, TOUCH_BAND_M, cnt, cen, vt,
                          pen], device=dev)
        bq = s0.body_q.numpy()
        bqd = s0.body_qd.numpy()
        R = {k: quat_to_matrix(bq[v, 3:]) for k, v in idx.items()}
        c = bq[idx["cylinder"], :3]
        v = bqd[idx["cylinder"], :3]
        w = bqd[idx["cylinder"], 3:]
        pip = rot_y(R[f"{FINGER}_proximal"], R[f"{FINGER}_distal"])
        servo = pip if kf else rot_y(R[f"{FINGER}_proximal"], R[f"{FINGER}_servo_link"])
        cnt_ = cnt.numpy().reshape(n, 2)
        cen_ = cen.numpy().reshape(n, 2, 3) / np.maximum(cnt_, 1)[..., None]
        vt_ = vt.numpy().reshape(n, 2, 3) / np.maximum(cnt_, 1)[..., None]
        pf = pad_force.numpy().reshape(n, 2, 3)
        f_cyl = -pf  # force on the cylinder from each pad (quasi-static pad)
        rad = c[:, None, :] - cen_
        rad[..., 1] = 0.0
        nrm = rad / np.maximum(np.linalg.norm(rad, axis=-1, keepdims=True), 1e-12)
        touching = cnt_ > 0
        fn = np.where(touching, (f_cyl * nrm).sum(-1), 0.0)
        ft = f_cyl - fn[..., None] * nrm
        slip = np.where(touching, np.linalg.norm(vt_, axis=-1), 0.0)
        mj = min_j.numpy()[: 2 * n].reshape(n, 2).min(1)
        finite = np.isfinite(bq.reshape(n, nb, 7)).all(axis=(1, 2)) & np.isfinite(pf).all(axis=(1, 2))
        return {"c": c, "v": v, "w": w, "pip": pip, "servo": servo, "touching": touching, "fn": fn, "ft": ft,
                "nrm": nrm, "cen": cen_, "slip": slip, "pen_mm": 1e3 * pen.numpy().reshape(n, 2).max(1),
                "min_j": mj, "finite": finite, "f_cyl": f_cyl}

    # loop residual per world: the loop joints of world w are info["loops"] + w * nj
    nj = info["nj"]
    jp, jc = model.joint_parent.numpy(), model.joint_child.numpy()
    Xp, Xc = model.joint_X_p.numpy(), model.joint_X_c.numpy()
    loop_j = np.array([[w * nj + k for k in info["loops"]] for w in range(n)])

    def loop_residual(bq):
        pa, ch = jp[loop_j], jc[loop_j]
        pw_ = bq[pa, :3] + np.einsum("wkij,wkj->wki", quat_to_matrix(bq[pa, 3:]), Xp[loop_j][..., :3])
        cw_ = bq[ch, :3] + np.einsum("wkij,wkj->wki", quat_to_matrix(bq[ch, 3:]), Xc[loop_j][..., :3])
        return 1e3 * np.linalg.norm(pw_ - cw_, axis=-1).max(1)

    A_mcp = np.asarray(next(j_ for j_ in desc["joints"] if j_["name"] == f"{FINGER}_fe")["anchor"], float)
    K_MCP = float(desc["servo"]["stall_torque_nm"]) * float(desc["servo"]["duty_per_rad"])
    fing = {"q": np.zeros(n), "m_ang": np.zeros(n), "m": None, "q_prev": np.zeros(n), "m_prev": np.zeros(n)}

    def poses_of(qv, mv):
        """(n,) flexion and MCP angle -> (2n, 7) proximal and distal poses (rotations about y)."""
        ap = np.interp(qv, ffk.q, ffk.ap)
        bb = np.interp(qv, ffk.q, ffk.b)
        out = np.zeros((n, 2, 7), np.float32)
        for k_, ang in enumerate((mv, mv + ap + bb)):
            out[:, k_, 1] = np.sin(ang / 2)  # quaternion about +y (xyzw)
            out[:, k_, 3] = 0.0
            out[:, k_, 4] = np.sin(ang / 2)
            out[:, k_, 6] = np.cos(ang / 2)
        out[:, :, 3:6] = 0.0
        out[:, 0, 4] = np.sin(mv / 2)
        out[:, 1, 4] = np.sin((mv + ap + bb) / 2)
        out[:, :, 1] = 0.0

        def Ry_apply(t, v):  # rotate (n, 3) vectors v by angles t about y
            c_, s_ = np.cos(t)[:, None], np.sin(t)[:, None]
            return np.stack((c_[:, 0] * v[:, 0] + s_[:, 0] * v[:, 2], v[:, 1], -s_[:, 0] * v[:, 0] + c_[:, 0] * v[:, 2]), 1)

        A = np.broadcast_to(A_mcp, (n, 3))
        t_m = A - Ry_apply(mv, A)
        As, Ab = np.broadcast_to(ffk.As, (n, 3)), np.broadcast_to(ffk.Ab, (n, 3))
        t_d = As + Ry_apply(ap, Ab - As) - Ry_apply(ap + bb, Ab)
        out[:, 0, :3] = t_m
        out[:, 1, :3] = Ry_apply(mv, t_d) + t_m
        return out.reshape(-1, 7)

    def finger_pose(q, m_ang):
        Rd, td = ffk.distal(float(q))
        Rm = FingerFK.Ry(float(m_ang))
        return Rm @ Rd, Rm @ td + (A_mcp - Rm @ A_mcp)

    def control_step(q_c, load=0.0):
        if kf:
            q_c = np.broadcast_to(np.asarray(q_c, float), (n,))
            if args.finger_command == "position":
                fing["q"][:] = q_c
            else:  # quasi-static impedance: relax q and the MCP angle toward K (cmd - x) + tau_pads = 0
                mp = fing["m"]
                if mp is not None:
                    f_now = -mp["f_cyl"]  # pad forces on the finger, low-passed (the pad rings)
                    fing["pf"] = f_now if fing.get("pf") is None else fing["pf"] + args.force_filter * (f_now - fing["pf"])
                    pf_ = fing["pf"]
                    for w_ in range(n):
                        tq_, tm_ = 0.0, 0.0
                        for k_ in range(2):
                            if not mp["touching"][w_, k_]:
                                continue
                            x_ = mp["cen"][w_, k_]
                            tm_ += float(np.cross(x_ - A_mcp, pf_[w_, k_])[1])
                            if k_ == 1:
                                R0, t0 = finger_pose(fing["q"][w_], fing["m_ang"][w_])
                                R1, t1 = finger_pose(fing["q"][w_] + 1e-4, fing["m_ang"][w_])
                                xl = R0.T @ (x_ - t0)
                                tq_ += float(pf_[w_, k_] @ ((R1 @ xl + t1) - x_)) / 1e-4
                        fing["q"][w_] += args.relax * ((q_c[w_] - fing["q"][w_]) + tq_ / K_Q)
                        fing["m_ang"][w_] += args.relax * ((0.0 - fing["m_ang"][w_]) + tm_ / K_MCP)
                else:
                    fing["q"][:] = 0.0
            loop_now = np.array([ffk.loop_residual_mm(float(x)) for x in fing["q"]])
            q_from, m_from = fing["q_prev"].copy(), fing["m_prev"].copy()
            set_load(load)
            for k_ in range(sub):  # the phalanges move smoothly within the control step
                a_ = (k_ + 1) / sub
                fin_pose.assign(poses_of(q_from + a_ * (fing["q"] - q_from), m_from + a_ * (fing["m_ang"] - m_from)))
                substep(load)
            fing["q_prev"], fing["m_prev"] = fing["q"].copy(), fing["m_ang"].copy()
            m = measure()
            fing["m"] = m
            live = ~frozen
            worst["loop_mm"][live] = np.maximum(worst["loop_mm"][live], loop_now[live])
            worst["pen_mm"][live] = np.maximum(worst["pen_mm"][live], m["pen_mm"][live])
            worst["min_j"][live] = np.minimum(worst["min_j"][live], m["min_j"][live])
            worst["finite"][live] &= m["finite"][live]
            return m
        th = s0.body_q.numpy()
        Rp = quat_to_matrix(th[idx[f"{FINGER}_proximal"], 3:])
        Rs = quat_to_matrix(th[idx[f"{FINGER}_servo_link"], 3:])
        q_now = fb.flexion(rot_y(Rp, Rs))
        r2 = fb.ratio(q_now) ** 2
        ke[pip_dofs] = K_Q / r2
        kd[pip_dofs] = D_Q / r2
        model.joint_target_ke.assign(ke)
        model.joint_target_kd.assign(kd)
        tq[pip_tq] = fb.servo(q_c)
        target.assign(tq)
        set_load(load)
        for _ in range(sub):
            substep(load)
        m = measure()
        bq = s0.body_q.numpy()
        live = ~frozen
        worst["loop_mm"][live] = np.maximum(worst["loop_mm"][live], loop_residual(bq)[live])
        worst["pen_mm"][live] = np.maximum(worst["pen_mm"][live], m["pen_mm"][live])
        worst["min_j"][live] = np.minimum(worst["min_j"][live], m["min_j"][live])
        worst["finite"][live] &= m["finite"][live]
        return m

    def set_cyl_drive(scale: float):
        if True:  # release over the same 30 steps: the cylinder's inverse mass and inertia ramp from 1e-4 of theirs to
            # theirs (geometrically) and its velocity is zeroed each step, so it settles into the pads' equilibrium
            # quasi-statically (the D6 drive ramp is not available, see build_kinematic)
            set_cyl_static(False, scale=float(10.0 ** (-4.0 * scale)))
            return
        ke[cyl_dofs[:, :2]] = 1e5 * scale
        kd[cyl_dofs[:, :2]] = 1e3 * scale + 0.5 / SHARE * (1 - scale)
        ke[cyl_dofs[:, 2]] = 10.0 / SHARE * scale
        kd[cyl_dofs[:, 2]] = 0.1 / SHARE * scale + 1e-4 / SHARE
        model.joint_target_ke.assign(ke)
        model.joint_target_kd.assign(kd)

    if False:
        tq[cyl_tq[:, 0]] = np.array([g["x_c_mm"] * 1e-3 for g, _ in envs])
        tq[cyl_tq[:, 1]] = -rho
        tq[cyl_tq[:, 2]] = 0.0
        target.assign(tq)
    newton.eval_fk(model, model.joint_q, model.joint_qd, s0)
    t0 = time.perf_counter()
    log = []

    def verbose(phase, m, k):
        if args.verbose and k % args.verbose == 0:
            e = 0
            print(f"{phase:8s} {k:4d} q {math.degrees(m['pip'][e]):6.2f} Np {m['fn'][e, 0]:6.3f} Nd {m['fn'][e, 1]:6.3f} "
                  f"c ({1e3 * (m['c'][e, 0] - MCP_X_M):6.2f},{1e3 * (m['c'][e, 2] - fz):6.2f}) slip {1e3 * m['slip'][e].max():6.2f} "
                  f"pen {m['pen_mm'][e]:.3f} J {m['min_j'][e]:.3f} loop {worst['loop_mm'][e]:.4f} "
                  f"bal {np.linalg.norm(m['f_cyl'][e].sum(0)):.3f} fcyl {np.round(m['f_cyl'][e].sum(0), 2)} "
                  f"v {np.round(1e3 * m['v'][e], 2)} gap {attach_gap_mm():.4f} mcp {math.degrees(mcp_angle()):.2f}", flush=True)

    a_np = (info["a_idx"].numpy(), info["a_body"].numpy(), info["a_local"].numpy())

    def attach_gap_mm():  # world 0: mounting particle vs its body point (ADMM attachment compliance)
        sel = a_np[0] < info["npart"]
        bq_ = s0.body_q.numpy()[a_np[1][sel]]
        pts = bq_[:, :3] + np.einsum("nij,nj->ni", quat_to_matrix(bq_[:, 3:]), a_np[2][sel])
        return 1e3 * float(np.linalg.norm(s0.particle_q.numpy()[a_np[0][sel]] - pts, axis=1).max())

    def mcp_angle():
        bq_ = s0.body_q.numpy()
        if kf:
            return float(fing["m_ang"][0])
        return float(rot_y(np.eye(3)[None], quat_to_matrix(bq_[idx[f"{FINGER}_proximal"][:1], 3:]))[0])

    for i in range(40):
        m = control_step(q_cmd * (i + 1) / 40)
        verbose("close", m, i)
    for i in range(args.hold_steps):
        m = control_step(q_cmd)
        verbose("hold", m, i)
    for i in range(30):
        set_cyl_drive(1.0 - (i + 1) / 30)
        m = control_step(q_cmd)
        verbose("release", m, i)
    speed = np.zeros(n)
    spin = np.zeros(n)
    for k in range(args.settle_steps):
        m = control_step(q_cmd)
        verbose("settle", m, k)
        if k >= args.settle_steps - 10:
            speed = np.maximum(speed, 1e3 * np.linalg.norm(m["v"][:, [0, 2]], axis=1))
            spin = np.maximum(spin, np.abs(m["w"][:, 1]))
    st = m
    wall["pre_s"] = time.perf_counter() - t0
    if args.debug_contacts:
        nsc = int(contacts.soft_contact_count.numpy()[0])
        sp = contacts.soft_contact_particle.numpy()[:nsc]
        po = info["pad_of"].numpy()
        kb = info["kin_body"].numpy()
        print("soft contacts", nsc, "by pad", np.bincount(po[sp][po[sp] >= 0], minlength=2 * n)[:4],
              "bonded", int((kb[sp] >= 0).sum()), "shapes", np.unique(contacts.soft_contact_shape.numpy()[:nsc]))
        nrc = int(contacts.rigid_contact_count.numpy()[0])
        print("rigid contacts", nrc, contacts.rigid_contact_shape0.numpy()[:nrc][:10], contacts.rigid_contact_shape1.numpy()[:nrc][:10])
        pq = s0.particle_q.numpy()
        c_ = st["c"][0]
        for k in range(2):
            sel = np.where(po == k)[0]
            d = np.sqrt((pq[sel, 0] - c_[0]) ** 2 + (pq[sel, 2] - c_[2]) ** 2) - rho
            print("pad", k, "min surface distance mm", 1e3 * d.min(), "n within 0.1 mm", int((d < 1e-4).sum()))

    pads_ok = (st["fn"] >= GATE_N).all(1) & st["touching"].all(1)
    still = (speed < GATE_SPEED_MM_S) & (spin < GATE_SPIN_RAD_S)
    nf = st["nrm"][..., [0, 2]]
    cosang = np.clip((nf[:, 0] * nf[:, 1]).sum(-1), -1, 1)
    ang = np.degrees(np.arccos(cosang))
    q_f = np.degrees(st["pip"])
    angle_ok = (np.abs(ang - q_f) <= GATE_ANGLE_DEG) & pads_ok
    pre_worst = {k: v.copy() for k, v in worst.items()}

    # load ramp
    c0 = st["c"].copy()
    nan = np.full(n, np.nan)
    f_slip = [nan.copy() for _ in SLIP_MM_S]
    f_loss, f_collapse, mu_eff, slip_pad = nan.copy(), nan.copy(), nan.copy(), np.full(n, -1)
    trace = []
    steps = int(MAX_FORCE_N / (RATE_N_S * DT_CONTROL)) + 1
    t1 = time.perf_counter()
    for i in range(steps):
        f = RATE_N_S * DT_CONTROL * (i + 1)
        m = control_step(q_cmd, f)
        verbose("ramp", m, i)
        disp = 1e3 * np.linalg.norm((m["c"] - c0)[:, [0, 2]], axis=1)
        vmax_mm = 1e3 * m["slip"].max(1)
        pad = m["slip"].argmax(1)
        for k, thr in enumerate(SLIP_MM_S):
            hit = np.isnan(f_slip[k]) & (vmax_mm > thr)
            if k == PRIMARY:
                fn_p = m["fn"][np.arange(n), pad]
                ft_p = np.linalg.norm(m["ft"][np.arange(n), pad], axis=1)
                mu_eff = np.where(hit, ft_p / np.maximum(fn_p, 1e-9), mu_eff)
                slip_pad = np.where(hit, pad, slip_pad)
            f_slip[k] = np.where(hit, f, f_slip[k])
        lost = (m["fn"][:, 0] < LOSS_N) | (m["fn"][:, 1] < LOSS_N)
        f_loss = np.where(np.isnan(f_loss) & lost, f, f_loss)
        f_collapse = np.where(np.isnan(f_collapse) & (disp > COLLAPSE_MM), f, f_collapse)
        done = ~(np.isnan(f_slip[PRIMARY]) & np.isnan(f_loss) & np.isnan(f_collapse)) | ~worst["finite"]
        frozen |= done  # run gates count until F_limit
        if i % 5 == 0:
            trace.append([round(f, 4), np.round(np.stack((disp, vmax_mm, m["fn"][:, 0], m["fn"][:, 1]), 1), 4).tolist()])
        if done.all() or (args.max_steps and i >= args.max_steps):
            break
    wall["ramp_s"] = time.perf_counter() - t1
    wall["sim_s_per_wall_s"] = (190 + i + 1) * DT_CONTROL / (wall["pre_s"] + wall["ramp_s"])

    def val(x):
        return None if not np.isfinite(x) else float(x)

    out = []
    for e, (g, dname) in enumerate(envs):
        events = {"slip": val(f_slip[PRIMARY][e]), "loss": val(f_loss[e]), "collapse": val(f_collapse[e])}
        hit = {k: v for k, v in events.items() if v is not None}
        first = min(hit, key=hit.get) if hit else None
        g0 = {"pads": bool(pads_ok[e]), "still": bool(still[e]), "angle": bool(angle_ok[e])}
        run_g = {"loop": bool(worst["loop_mm"][e] <= GATE_LOOP_MM), "finite": bool(worst["finite"][e]),
                 "pad": bool(worst["min_j"][e] > GATE_MIN_J and worst["pen_mm"][e] <= GATE_PEN_MM)}
        out.append({
            "rho_mm": g["rho_mm"], "q0_deg": g["q0_deg"], "x_c_mm": g["x_c_mm"], "direction": dname,
            "q_cmd_deg": float(np.degrees(q_cmd[e])),
            "pre": {"q_finger_deg": float(q_f[e]), "normal_angle_deg": float(ang[e]),
                    "n_proximal": float(st["fn"][e, 0]), "n_distal": float(st["fn"][e, 1]),
                    "f_cyl_n": st["f_cyl"][e].tolist(), "force_balance_n": float(np.linalg.norm(st["f_cyl"][e].sum(0))),
                    "centre_face_mm": [1e3 * (st["c"][e, 0] - MCP_X_M), 1e3 * (st["c"][e, 2] - fz)],
                    "contact_centroid_face_mm": [[1e3 * (st["cen"][e, k, 0] - MCP_X_M), 1e3 * (st["cen"][e, k, 2] - fz)]
                                                 for k in range(2)],
                    "speed_mm_s": float(speed[e]), "spin_rad_s": float(spin[e]),
                    "loop_mm": float(pre_worst["loop_mm"][e]), "pen_mm": float(pre_worst["pen_mm"][e]),
                    "min_j": float(pre_worst["min_j"][e])},
            "run_gates": {**run_g, "loop_mm": float(worst["loop_mm"][e]), "pen_mm": float(worst["pen_mm"][e]),
                          "min_j": float(worst["min_j"][e])},
            "gate0": {"pass": bool(all(g0.values()) and all(run_g.values())), **g0, **{f"run_{k}": v for k, v in run_g.items()}},
            "limit": {"f_limit_n": None if first is None else hit[first], "event": first, **events,
                      "slip_by_threshold": {f"{t:g}": val(f_slip[k][e]) for k, t in enumerate(SLIP_MM_S)},
                      "mu_eff_at_slip": val(mu_eff[e]),
                      "slip_pad": None if slip_pad[e] < 0 else SIDES[int(slip_pad[e])]},
            "trace": [[row[0], *row[1][e]] for row in trace],
        })
    tag = f"_{args.tag}" if args.tag else ""
    rid = common.run_id(f"nc_{args.solver}_{args.hand}_mu{args.mu:g}_r{args.radius_mm:g}{tag}")
    path = common.write_json(OUT / f"{rid}.json", {
        "solver": args.solver, "hand": args.hand, "mu": args.mu, "radius_mm": args.radius_mm, "tag": args.tag,
        "settings": {"substeps": sub, "iterations": args.iterations, "dt_control": DT_CONTROL, "share": SHARE,
                     "rate_n_s": RATE_N_S, "max_force_n": MAX_FORCE_N, "E_pa": E_PA, "nu": NU, "rho_pad": RHO_PAD,
                     "cell_len_m": CELL_LEN_M, "cell_thk_m": CELL_THK_M, "cells_width": CELLS_WIDTH,
                     "particle_radius_m": PARTICLE_RADIUS_M, "soft_ke": args.soft_ke, "soft_kd": args.soft_kd,
                     "soft_margin": args.soft_margin, "joint_ke": args.joint_ke, "rigid_ke": args.rigid_ke,
                     "rigid_kd": args.rigid_kd, "particle_mu": model.soft_contact_mu,
                     "armature": args.armature, "react_filter": args.react_filter, "coupling": args.coupling,
                     "finger": args.finger, "full_surface": args.full_surface, "xpbd_relax": args.xpbd_relax,
                     "finger_command": args.finger_command, "relax": args.relax, "min_q0": args.min_q0,
                     "friction_eps": getattr(args, "friction_eps", None),
                     "damp_pa_s": TET_DAMP[0], "force_filter": args.force_filter, "mu_lame": MU_LAME, "lambda_lame": LAMBDA_LAME,
                     "attach_ke": args.attach_ke, "attach_kd": args.attach_kd, "admm_iterations": args.admm_iterations,
                     "admm_rho": args.admm_rho, "admm_gamma": args.admm_gamma, "admm_baumgarte": args.admm_baumgarte,
                     "pads": info["pads"], "only": args.only, "directions": args.directions},
        "gates": {"pad_n": GATE_N, "speed_mm_s": GATE_SPEED_MM_S, "spin_rad_s": GATE_SPIN_RAD_S,
                  "angle_deg": GATE_ANGLE_DEG, "loop_mm": GATE_LOOP_MM, "pen_mm": GATE_PEN_MM, "min_j": GATE_MIN_J},
        "wall": wall, "envs": out, "manifest": common.manifest(command=sys.argv)})
    ok = sum(e["gate0"]["pass"] for e in out)
    print(f"{args.solver} {args.hand} mu {args.mu:g} r {args.radius_mm:g}: gates {ok}/{n}; "
          f"pads {pads_ok.sum()} still {still.sum()} angle {angle_ok.sum()} loop {(worst['loop_mm'] <= GATE_LOOP_MM).sum()} "
          f"finite {worst['finite'].sum()} pad {((worst['min_j'] > 0) & (worst['pen_mm'] <= GATE_PEN_MM)).sum()}; "
          f"wall {wall['pre_s'] + wall['ramp_s']:.0f} s")
    for e in out:
        print(f"  q0 {e['q0_deg']:5.1f} x_c {e['x_c_mm']:6.2f} {e['direction']:5s} Np {e['pre']['n_proximal']:6.3f} "
              f"Nd {e['pre']['n_distal']:6.3f} ang {e['pre']['normal_angle_deg']:6.2f}/{e['pre']['q_finger_deg']:6.2f} "
              f"gate {int(e['gate0']['pass'])} {e['limit']['event']} {e['limit']['f_limit_n']} "
              f"loop {e['run_gates']['loop_mm']:.3f} pen {e['run_gates']['pen_mm']:.3f} J {e['run_gates']['min_j']:.3f}")
    print(path)
    return 0


# ------------------------------------------------------------------------------------------------------------- material
def material(args) -> int:
    """Pre-registered material check: a 7 mm pad block (41 x 19 mm, the proximal pad of U) between two kinematic
    layers, sheared (top moved along the length by 2 % of the thickness) and compressed (top moved 2 % into it); the
    reaction from the solver's own element energy after it settles, against linear elasticity: shear G A / t, and the
    compression of the bonded block (reported; reference: the same block on the other solver)."""
    import newton
    import warp as wp

    wp.config.quiet = True
    desc = json.loads(hand_json("U").read_text())
    box = dict(pad_box(desc, "proximal"))
    box["center"], box["quat_wxyz"] = [0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]
    L, t, W = (2.0 * float(h) for h in box["half_extents"])
    out = {}
    for case, disp in (("shear", (0.02 * t, 0.0, 0.0)), ("compression", (0.0, -0.02 * t, 0.0))):
        b = newton.ModelBuilder()
        b.gravity = 0.0
        (a, e), mount, face, dims = soft_pad(b, box)
        top = face
        for i in mount + top:
            b.particle_mass[i] = 0.0
        if args.solver == "vbd":
            b.color()
        model = b.finalize()
        n_part = model.particle_count
        kin_body = np.full(n_part, -1, np.int32)
        kin_pad = np.full(n_part, -1, np.int32)
        kin_body[mount] = 0
        kin_pad[mount] = 0
        kin_body[top] = 0
        kin_pad[top] = 1
        dev = model.device
        K = make_kernels()
        args.mu = 1.0
        solver = make_solver(model, args)
        s0, s1, ctrl = model.state(), model.state(), model.control()
        q = s0.particle_q.numpy()
        q[top] += np.asarray(disp, np.float32)
        s0.particle_q.assign(q)
        s1.particle_q.assign(q)
        pf = wp.zeros(2, dtype=wp.vec3, device=dev)
        mj = wp.zeros(2, dtype=float, device=dev)
        body_q = wp.zeros(1, dtype=wp.transform, device=dev)
        body_com = wp.zeros(1, dtype=wp.vec3, device=dev)
        body_f = wp.zeros(1, dtype=wp.spatial_vector, device=dev)
        tet_pad = wp.zeros(model.tet_count, dtype=int, device=dev)
        hist = []
        dt = DT_CONTROL / args.substeps
        for k in range(int(round(2.0 / dt))):
            s0.particle_qd.zero_()
            solver.step(s0, s1, ctrl, None, dt)
            s0, s1 = s1, s0
            if k % max(1, int(round(0.25 / dt))) == 0 or k == int(round(2.0 / dt)) - 1:
                pf.zero_()
                wp.launch(K["reaction"], dim=model.tet_count,
                          inputs=[s0.particle_q, model.tet_indices, model.tet_poses, model.tet_materials,
                                  model.tet_activations, wp.array(kin_body, dtype=int, device=dev),
                                  wp.array(kin_pad, dtype=int, device=dev), 0 if args.solver == "vbd" else 1, body_q,
                                  body_com, 0, body_f, pf, mj, tet_pad], device=dev)
                hist.append(pf.numpy()[1].tolist())
        f_top = np.asarray(hist[-1])
        axis = 0 if case == "shear" else 1
        k_meas = abs(f_top[axis]) / abs(disp[axis])
        ref = MU_LAME * L * W / t if case == "shear" else None
        out[case] = {"disp_m": list(disp), "force_top_n": f_top.tolist(), "stiffness_n_m": k_meas,
                     "linear_elastic_n_m": ref, "ratio": None if ref is None else k_meas / ref, "history": hist}
        print(f"{args.solver} {case}: k = {k_meas:.4g} N/m" + ("" if ref is None else f" (linear elastic {ref:.4g}, "
                                                                                     f"ratio {k_meas / ref:.3f})"))
    out["pass"] = bool(0.75 <= out["shear"]["ratio"] <= 1.25)
    rid = common.run_id(f"material_{args.solver}")
    print(common.write_json(OUT / f"{rid}.json", {"solver": args.solver, "substeps": args.substeps,
                                                    "iterations": args.iterations, "E_pa": E_PA, "nu": NU, **out}))
    return 0


# -------------------------------------------------------------------------------------------------------------- analyze
def latest(solver: str, hand: str, mu: float, radius: float, tag: str | None = None) -> dict | None:
    t = f"_{tag}" if tag else ""
    found = None
    for f in sorted(OUT.glob(f"nc_{solver}_{hand}_mu{mu:g}_r{radius:g}{t}_2*.json")):
        d = json.loads(f.read_text())
        if d["settings"].get("only") is None and not d["settings"].get("directions"):
            found = d
    return found


def key(e: dict) -> tuple:
    return (e["q0_deg"], round(float(e["x_c_mm"]), 3), e["direction"])


def friction_pairs(solver: str, hand: str, tag: str | None = None) -> dict:
    """table_signed.isaac_friction: per (radius, q0, x_c, direction), D = F(2.0) - F(1.3) on O and on the hand,
    where all four runs pass their gates and have an F_limit, and O's effect is not zero."""
    out = {}
    for r in (15.0, 20.0):
        runs = {(h, m): latest(solver, h, m, r, tag) for h in ("O", hand) for m in (1.3, 2.0)}
        if any(v is None for v in runs.values()):
            continue
        by = {hm: {key(e): e for e in d["envs"]} for hm, d in runs.items()}
        for k in by[("O", 1.3)]:
            es = {hm: by[hm].get(k) for hm in by}
            if any(e is None or not e["gate0"]["pass"] or e["limit"]["f_limit_n"] is None for e in es.values()):
                continue
            d_o = es[("O", 2.0)]["limit"]["f_limit_n"] - es[("O", 1.3)]["limit"]["f_limit_n"]
            d_h = es[(hand, 2.0)]["limit"]["f_limit_n"] - es[(hand, 1.3)]["limit"]["f_limit_n"]
            if abs(d_o) >= 1e-9:
                out[(r,) + tuple(k)] = (d_h, d_o)
    return out


def analyze(args) -> int:
    result = {"note": "Newton deformable pads (newton_compliant_pad.py); E = median |D_H - D_O| / |D_O| per "
                      "placement-direction pair, table_signed.isaac_friction pairs and gates; forces per finger",
              "solvers": {}}
    for solver in ("vbd", "xpbd"):
        row = {"hands": {}, "gate_pass": {}, "events": {}, "wall_s": 0.0, "material": None}
        mats = sorted(OUT.glob(f"material_{solver}_*.json"))
        if mats:
            mt = json.loads(mats[-1].read_text())
            row["material"] = {"shear_ratio": mt["shear"]["ratio"], "compression_n_m": mt["compression"]["stiffness_n_m"],
                               "pass": mt["pass"]}
        for h in ("O", "mrmid_free", "conv_e25", "U"):
            for mu in (1.3, 2.0):
                tot = ok = 0
                ev = {}
                for r in (15.0, 20.0):
                    d = latest(solver, h, mu, r, args.tag)
                    if d is None:
                        continue
                    row["wall_s"] += d["wall"].get("pre_s", 0.0) + d["wall"].get("ramp_s", 0.0) + d["wall"].get("build_s", 0.0)
                    for e in d["envs"]:
                        tot += 1
                        ok += e["gate0"]["pass"]
                        for g in ("pads", "still", "angle", "run_loop", "run_finite", "run_pad"):
                            ev.setdefault(g, 0)
                            ev[g] += bool(e["gate0"][g])
                        if e["gate0"]["pass"]:
                            ev.setdefault(f"event_{e['limit']['event']}", 0)
                            ev[f"event_{e['limit']['event']}"] += 1
                if tot:
                    row["gate_pass"][f"{h}_mu{mu:g}"] = {"pass": ok, "total": tot, "rate": ok / tot, **ev}
        for name, h in HANDS_TABLE.items():
            if h == "O":
                continue
            pr = friction_pairs(solver, h, args.tag)
            if not pr:
                continue
            b = np.array([(dh - do) / do for dh, do in pr.values()])
            row["hands"][name] = {"hand": h, "E": float(np.median(np.abs(b))), "pairs": int(len(b)),
                                  "dagger": bool(len(b) < 10), "bias_median": float(np.median(b)),
                                  "bias_q25": float(np.percentile(b, 25)), "bias_q75": float(np.percentile(b, 75)),
                                  "O_effect_median_n": float(np.median([do for _, do in pr.values()])),
                                  "O_effect_median_n_full_hand": SHARE * float(np.median([do for _, do in pr.values()]))}
        result["solvers"][solver] = row
        for name, v in row["hands"].items():
            print(f"{solver:5s} {name:9s} E {100 * v['E']:6.1f}% pairs {v['pairs']:3d}{' (dagger)' if v['dagger'] else ''} "
                  f"bias {100 * v['bias_median']:+6.1f}% O effect {v['O_effect_median_n']:+.3f} N")
    DATA.parent.mkdir(parents=True, exist_ok=True)
    DATA.write_text(json.dumps(result, indent=1) + "\n")
    print(DATA)
    return 0


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("command", choices=("run", "material", "analyze"))
    p.add_argument("--solver", choices=("vbd", "xpbd"), default="vbd")
    p.add_argument("--hand", default="O")
    p.add_argument("--mu", type=float, default=1.3)
    p.add_argument("--radius_mm", type=float, default=15.0)
    p.add_argument("--only", type=int, default=None, help="first N placements (smoke test; analyze ignores the run)")
    p.add_argument("--directions", nargs="+", default=None, help="a subset of the load directions (smoke test)")
    p.add_argument("--substeps", type=int, default=10, help="physics substeps per 1/30 s control step")
    p.add_argument("--iterations", type=int, default=10)
    p.add_argument("--soft_ke", type=float, default=3.0e4, help="particle-shape contact stiffness [N/m] (VBD)")
    p.add_argument("--soft_kd", type=float, default=0.28228017516945547)
    p.add_argument("--soft_margin", type=float, default=1.0e-4, help="particle-shape contact detection margin [m]")
    p.add_argument("--joint_ke", type=float, default=1.0e6, help="VBD structural joint stiffness")
    p.add_argument("--rigid_ke", type=float, default=2.5e3, help="cylinder rigid-contact ke (as the hand's shapes)")
    p.add_argument("--rigid_kd", type=float, default=100.0)
    p.add_argument("--max_steps", type=int, default=None)
    p.add_argument("--debug_substeps", type=int, default=0)
    p.add_argument("--debug_contacts", action="store_true")
    p.add_argument("--finger", choices=("kinematic", "dynamic"), default="kinematic",
                   help="kinematic: the finger posed from its closure table at the commanded flexion (position hold, "
                        "LUMO-style bonded pads); dynamic: the hand's articulation in the solver (failed, kept for the record)")
    p.add_argument("--full_surface", type=int, default=0,
                   help="VBD: full-surface rigid-soft contact (LUMO's setting; tunnels intermittently here, vertex contacts "
                        "reproduce a pressed load within 3 %%, scratch test)")
    p.add_argument("--hold_steps", type=int, default=30)
    p.add_argument("--settle_steps", type=int, default=90)
    p.add_argument("--finger_command", choices=("impedance", "position"), default="impedance",
                   help="kinematic finger: quasi-static impedance (flexion K 5 N m/rad, MCP the servo's kp, relaxed each "
                        "control step against the pads' forces) or position hold")
    p.add_argument("--friction_eps", type=float, default=1e-2,
                   help="VBD friction regularisation speed [m/s] (below it friction is viscous; Newton's default 1e-2)")
    p.add_argument("--force_filter", type=float, default=1.0, help="EMA weight of the pad forces fed to the impedance")
    p.add_argument("--tet_damp", type=float, default=None, help="pad damping [Pa s] (default LUMO's 10)")
    p.add_argument("--relax", type=float, default=0.2, help="impedance relaxation per control step")
    p.add_argument("--min_q0", type=float, default=70.0,
                   help="placements below cannot hold at mu 1.3 (no two-contact equilibrium for q0 + 5 < 180 - 2 atan 1.3)")
    p.add_argument("--xpbd_relax", type=float, default=0.2, help="XPBD soft-body relaxation")
    p.add_argument("--coupling", choices=("admm", "kinematic"), default="admm",
                   help="pad mounting: Newton's ADMM body-particle attachments (hand and pads+cylinder as two entries "
                        "of the same solver) or kinematic mounting nodes with explicit reaction (unstable, kept for the record)")
    p.add_argument("--attach_ke", type=float, default=1.0e4, help="ADMM attachment stiffness per mounting node [N/m]")
    p.add_argument("--attach_kd", type=float, default=0.0)
    p.add_argument("--admm_iterations", type=int, default=5)
    p.add_argument("--admm_rho", type=float, default=50.0)
    p.add_argument("--admm_gamma", type=float, default=0.1)
    p.add_argument("--admm_baumgarte", type=float, default=0.01)
    p.add_argument("--armature", type=float, default=None, help="servo armature emulated as body inertia [kg m^2] "
                   "(default: the export's, as MuJoCo-Warp)")
    p.add_argument("--react_filter", type=float, default=1.0, help="EMA weight of the pad wrench on the phalanges")
    p.add_argument("--tag", default=None)
    p.add_argument("--verbose", type=int, default=0, help="print environment 0 every N control steps")
    args = p.parse_args(argv)
    if args.tet_damp is not None:
        TET_DAMP[0] = args.tet_damp
    return {"run": run, "material": material, "analyze": analyze}[args.command](args)


if __name__ == "__main__":
    raise SystemExit(main())
