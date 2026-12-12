"""Stay in Touch Phase II P0.1 (Study 2): pad surface curvature and point-contact fidelity.

Pads 40 x 19 mm, central (maximum) thickness 4 mm, mounting face at z = -4 mm, crown top at z = 0; the crowns remove
material toward the edges (edge thickness = 4 mm - crown), so no profile is thicker than the flat pad. Profiles are
built by the hand's own generator (``code_isaaclab.contact_interface.pad_mesh``) and collided as one convex hull.

For each profile, the same morphology's hydroelastic response (pad 1e9 Pa/m, objects 1e11 Pa/m) is the reference:
this is model agreement, not physical accuracy (no FEM or measurement of these profiles). Point contact is run with
the training stiffness (common parameters) and with one stiffness per profile calibrated on one condition (sphere
R10, 5 N, at the pad centre), then frozen and evaluated on held-out loads, objects, orientations and locations.

Run with Newton 1.9 (the sim/ environment: uv run python curvature.py out.json)."""
import json, os, sys, time
import numpy as np, warp as wp, newton
from newton.geometry import HydroelasticSDF
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation as Rn
sys.path.insert(0, "/home/dk/workspace/cmd_framework/sim/isaaclab/src/code_isaaclab")
import importlib.util
_spec = importlib.util.spec_from_file_location("ci", "/home/dk/workspace/cmd_framework/sim/isaaclab/src/code_isaaclab/contact_interface.py")
ci = importlib.util.module_from_spec(_spec); sys.modules["ci"] = ci; _spec.loader.exec_module(ci)
wp.config.quiet = True
MM = 1e-3; HALF = (0.020, 0.002, 0.0095)  # pad half extents: length, thickness, width
KE0 = 6.9e3; LAT_K, LAT_C = 300.0, 3.0

PROFILES = {  # name: PadProfile or None (box)
    "flat (box)": None,
    "flat (mesh)": ci.PadProfile("flat"),
    "transverse 0.5": ci.PadProfile("t", crown_mm=0.5, across_width=True),
    "transverse 1": ci.PadProfile("t", crown_mm=1.0, across_width=True),
    "transverse 2": ci.PadProfile("t", crown_mm=2.0, across_width=True),
    "transverse 3": ci.PadProfile("t", crown_mm=3.0, across_width=True),
    "longitudinal 1": ci.PadProfile("l", crown_mm=1.0),
    "longitudinal 3": ci.PadProfile("l", crown_mm=3.0),
    "dome 0.5x0.5": ci.PadProfile("d", crown_mm=0.5, crown_wid_mm=0.5, dome_grid=(11, 5)),
    "dome 1x1": ci.PadProfile("d", crown_mm=1.0, crown_wid_mm=1.0, dome_grid=(11, 5)),
    "dome 1.5x1.5": ci.PadProfile("d", crown_mm=1.5, crown_wid_mm=1.5, dome_grid=(11, 5)),
    "ellipsoidal 0.5x2": ci.PadProfile("e", crown_mm=0.5, crown_wid_mm=2.0, dome_grid=(11, 5)),
    "rounded flat (ellipse 6)": ci.PadProfile("r", ellipse_mm=6.0, across_width=True),
    "half-ellipse (ellipse 4)": ci.PadProfile("h", ellipse_mm=4.0, across_width=True),
    "sine-wave (V1W)": "wave",  # SiT Study 2 morphology W: base box + one dome hull per crest (wave_pad.py)
    "bump": "bump",  # SiT Study 2 reference: sphere primitives on a box base
    "bump_s6": "bump_s6",  # SiT Study 2 candidate S6: the SSoT's collision shapes (staggered spheres, pitch 6, on a box base)
    "split4": "split4",  # SiT Study 2 seam control: the flat box in 4 colliders
}
CASES = {  # name: (object, load list, lateral offset [m], yaw [deg])
    "sphere centre": ("sphere", (1.0, 2.0, 5.0, 10.0, 20.0), 0.0, 0.0),
    "sphere off-centre 6 mm": ("sphere", (2.0, 5.0, 10.0), 6 * MM, 0.0),
    "cylinder across": ("cylinder", (2.0, 5.0, 10.0, 20.0), 0.0, 0.0),
    "cylinder along": ("cylinder", (2.0, 5.0, 10.0, 20.0), 0.0, 90.0),
    "flat block": ("flat", (2.0, 5.0, 10.0, 20.0), 0.0, 0.0),
}

def pad_mesh(profile):
    pts, _, _ = ci.pad_mesh(HALF, profile)
    pts = np.asarray(pts)[:, [0, 2, 1]]  # local (length, thickness, width) -> world (x, y, z)
    pts[:, 2] -= HALF[1]  # top of the profile at z = 0 for the full-thickness point
    pts[:, 2] -= pts[:, 2].max()
    h = ConvexHull(pts); return newton.Mesh(pts.astype(np.float32), h.simplices.astype(np.int32).ravel())

COLLISION = os.environ.get("SIT_COLLISION", "newton")
"""Point-contact collision detection: ``newton`` (Newton's CollisionPipeline, contacts handed to the MuJoCo-Warp solver)
or ``mujoco`` (MuJoCo-Warp's own collision detection, ``use_mujoco_contacts=True``: the training environment's
setting). The solver is MuJoCo-Warp either way; hydroelastic always uses Newton's pipeline."""


CONTACT_MODEL = os.environ.get("SIT_CONTACT_MODEL", "scene")
"""``scene``: the contact parameters these standalone scenes have used (ke, kd = 2 sqrt(0.03 ke), MuJoCo defaults
otherwise). ``train``: the training hand's ``pad13_condim4_v1`` (sim/isaaclab/src/code_isaaclab/contact_model.py):
ke = (1 / 0.012)^2, kd = 2 / 0.012, solimp (0.95, 0.99, 0.001, 0.5, 2) on every shape, condim 4 and torsional friction
0.003 m on the pad and the object, impratio 1000, and the objects' own inertia."""
TRAIN_KE, TRAIN_KD = (1 / 0.012) ** 2, 2 / 0.012
HYDRO_RES = int(os.environ.get("SIT_HYDRO_RES", "64"))  # SiT Study 2 G: hydroelastic SDF resolution, narrow band [m],
HYDRO_BAND = float(os.environ.get("SIT_HYDRO_BAND", "0.006"))  # contact reduction and moment matching (defaults: the
HYDRO_REDUCE = os.environ.get("SIT_HYDRO_REDUCE", "1") == "1"  # Study 2 scenes' settings)
HYDRO_MOMENT = os.environ.get("SIT_HYDRO_MOMENT", "0") == "1"


def hydro_config():
    return HydroelasticSDF.Config(reduce_contacts=HYDRO_REDUCE, **({"moment_matching": True} if HYDRO_MOMENT else {}))
TRAIN_GAP = 0.01  # m: every training geom's gap (dumped from the training MuJoCo-Warp model)
SUBSTEPS = int(os.environ.get("SIT_SUBSTEPS", "4"))
PAD_BODY = os.environ.get("SIT_PAD_BODY", "world")
"""``world``: pad and backing are static shapes; ``fixed``: they sit on a body welded to the world."""
"""Physics substeps per 1/240 s step (4: these scenes' 1/960 s; 1: the training hand's 1/240 s)."""


class MujocoContacts:
    """Stands in for a CollisionPipeline when MuJoCo-Warp detects contacts itself: nothing to collide or hand over."""
    def contacts(self): return None
    def collide(self, state, contacts): pass


def make_cfg(mode, ke):
    """The shape-config factory for a scene: cfg(kind, mesh=False) with kind in pad, rigid, obj."""
    hydro = mode == "hydro"; train = CONTACT_MODEL == "train" and not hydro
    def cfg(kind, mesh=False):
        kd = TRAIN_KD if train else 2 * np.sqrt(ke * 0.03)
        tors = 0.003 if train and kind in ("pad", "obj") else 0.0
        c = newton.ModelBuilder.ShapeConfig(mu=1.3 if kind == "pad" else 0.5, ke=ke, kd=kd, gap=TRAIN_GAP if train else 0.001, margin=0.0, density=1.0, mu_torsional=tors, mu_rolling=0.0)
        if hydro:
            c.is_hydroelastic = True; c.kh = 1e9 if kind == "pad" else 1e11
            if not mesh: c.sdf_max_resolution = HYDRO_RES; c.sdf_narrow_band_range = (-HYDRO_BAND, HYDRO_BAND)
        return c
    return cfg


def add_pad(b, profile, cfg, hydro, pb, narrow_backing=False):
    """The pad and its backing on body ``pb`` (-1: static), in the pad frame (face at z = 0, normal +z). Returns the
    backing's shape index."""
    if isinstance(profile, str) and profile == "wave":
        import wave_pad
        wave_pad.add(b, cfg, hydro, body=pb)
    elif isinstance(profile, str) and profile == "bump":  # SiT Study 2 reference: R 1.5 mm sphere bumps, 0.8 mm exposed, 4 mm pitch
        rb, expo = 1.5 * MM, 0.8 * MM
        b.add_shape_box(pb, xform=wp.transform((0, 0, -expo - (2 * HALF[1] - expo) / 2), wp.quat_identity()), hx=HALF[0], hy=HALF[2], hz=(2 * HALF[1] - expo) / 2, cfg=cfg("pad"))
        for x in np.arange(-18, 18.1, 4) * MM:
            for y in np.arange(-8, 8.1, 4) * MM:
                b.add_shape_sphere(pb, xform=wp.transform((float(x), float(y), -rb), wp.quat_identity()), radius=rb, cfg=cfg("pad"))
    elif isinstance(profile, str) and profile == "bump_s6":  # SSoT shapes (core.contact_surface), pad frame as here
        from core.contact_surface import collision_shapes, pad as ssot_pad
        for sh in collision_shapes(ssot_pad("bump_s6")):
            if sh.kind == "box":
                b.add_shape_box(pb, xform=wp.transform(tuple(float(v) for v in sh.pos), wp.quat_identity()), hx=sh.size[0], hy=sh.size[1], hz=sh.size[2], cfg=cfg("pad"))
            else:
                b.add_shape_sphere(pb, xform=wp.transform(tuple(float(v) for v in sh.pos), wp.quat_identity()), radius=sh.size[0], cfg=cfg("pad"))
    elif isinstance(profile, str) and profile == "split4":  # the flat box cut into 4 colliders along its length (seam control)
        for i in range(4):
            xa = -HALF[0] + i * HALF[0] / 2
            b.add_shape_box(pb, xform=wp.transform((xa + HALF[0] / 4, 0, -HALF[1]), wp.quat_identity()), hx=HALF[0] / 4, hy=HALF[2], hz=HALF[1], cfg=cfg("pad"))
    elif profile is None:
        b.add_shape_box(pb, xform=wp.transform((0, 0, -HALF[1]), wp.quat_identity()), hx=HALF[0], hy=HALF[2], hz=HALF[1], cfg=cfg("pad"))
    else:
        m = pad_mesh(profile)
        if hydro: m.build_sdf(max_resolution=HYDRO_RES, narrow_band_range=(-HYDRO_BAND, HYDRO_BAND), margin=0.005)
        b.add_shape_convex_hull(pb, mesh=m, cfg=cfg("pad", mesh=True))
    bx, by = (HALF[0], HALF[2]) if narrow_backing else (0.03, 0.02)  # narrow: the backing no wider than the pad, as a finger link
    b.add_shape_box(pb, xform=wp.transform((0, 0, -4 * MM - 5 * MM), wp.quat_identity()), hx=bx, hy=by, hz=5 * MM, cfg=cfg("rigid"))
    return len(b.shape_material_mu) - 1


def apply_train_attrs(b):
    """The training model's condim 4 (shapes with torsional friction) and solimp on every shape."""
    train = True
    if train:  # as contact_model.NewtonMJWarpContactManager sets them
        from newton._src.solvers.mujoco.solver_mujoco import vec5
        condim, solimp = b.custom_attributes["mujoco:condim"], b.custom_attributes["mujoco:geom_solimp"]
        for attr in (condim, solimp):
            if attr.values is None: attr.values = {}
        for i in range(len(b.shape_material_mu)):
            solimp.values[i] = vec5(0.95, 0.99, 0.001, 0.5, 2.0)
            if b.shape_material_mu_torsional[i] > 0: condim.values[i] = 4


MULTICCD = os.environ.get("SIT_MULTICCD", "0") == "1"
"""MuJoCo-Warp's multi-CCD contact generation (up to 4 contacts per convex geom pair); the training environment's
default (Isaac Lab ``MJWarpSolverCfg.enable_multiccd``) is off. Only the solver flag changes."""


def effective_config(solver):
    """What the converted MuJoCo model actually uses: versions, the multi-CCD and native-CCD settings, margins, gaps."""
    import mujoco, newton
    m = solver.mj_model
    try:
        import mujoco_warp; mjw_v = getattr(mujoco_warp, "__version__", "?")
    except Exception: mjw_v = "?"
    return {"newton": newton.__version__, "mujoco_warp": mjw_v, "multiccd": not bool(m.opt.disableflags & int(mujoco.mjtDisableBit.mjDSBL_MULTICCD)),
            "nativeccd": not bool(m.opt.disableflags & int(mujoco.mjtDisableBit.mjDSBL_NATIVECCD)), "disableflags": int(m.opt.disableflags),
            "ccd_iterations": int(m.opt.ccd_iterations), "ccd_tolerance": float(m.opt.ccd_tolerance),
            "geom_types": sorted({mujoco.mjtGeom(int(t)).name for t in m.geom_type}), "margin": sorted({float(x) for x in m.geom_margin}),
            "gap": sorted({float(x) for x in m.geom_gap})}


def solver_opts(mode):
    hydro = mode == "hydro"; train = CONTACT_MODEL == "train" and not hydro
    mj = COLLISION == "mujoco" and not hydro
    return dict(use_mujoco_contacts=mj, enable_multiccd=MULTICCD and not hydro, solver="newton", integrator="implicitfast", cone="elliptic", njmax=3000, nconmax=1000, iterations=100 if train else 20, ls_iterations=50, impratio=1000.0 if train else 10.0, **(dict(tolerance=1e-6) if train else {}))


def scene(profile, obj, mode, ke, yaw, y_off, inertia=None, tilt_deg=0.0, z0=None, mass=0.030, x_off=0.0, build_only=False, narrow_backing=False):
    """``inertia``: override the object's rotational inertia [kg m^2] (a large value holds its orientation, as an
    indenter guided on a load frame). ``tilt_deg``: the object tilted about the pad's length axis (x) after ``yaw``.
    ``z0``: the object's start height [m] (default: just above the face). ``mass`` [kg]. ``build_only``: return the
    unfinalized builder (for replication), with the solver options as a dict.
    Profiles: a PadProfile, None (flat box), "wave" (W), "bump" (sphere bumps on a box base), "split4" (the flat box
    cut into 4 colliders along its length). The model records ``sit_obj_shape`` (0) and ``sit_backing_shape``."""
    hydro = mode == "hydro"; train = CONTACT_MODEL == "train" and not hydro
    b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    if train: newton.solvers.SolverMuJoCo.register_custom_attributes(b)
    cfg = make_cfg(mode, ke)
    # the object is body 0 (the scenes index it so); in the welded-pad variant the pad's body comes after it
    oc = cfg("obj"); q = wp.quat_from_axis_angle(wp.vec3(0, 0, 1), float(np.radians(yaw)))
    if tilt_deg: q = wp.mul(wp.quat_from_axis_angle(wp.vec3(1, 0, 0), float(np.radians(tilt_deg))), q)
    R = 10 * MM if obj == "sphere" else 15 * MM if obj == "cylinder15" else 5 * MM
    HH = 35 * MM if obj == "cylinder15" else 8 * MM  # cylinder half length; cylinder15 is the walk task's object
    obj = "cylinder" if obj == "cylinder15" else obj
    body = b.add_body(xform=wp.transform((x_off, y_off, (R + 0.0003) if z0 is None else z0), q))
    if obj == "sphere": b.add_shape_sphere(body, radius=R, cfg=oc)
    elif obj == "cylinder": b.add_shape_cylinder(body, xform=wp.transform((0, 0, 0), wp.quat_from_axis_angle(wp.vec3(1, 0, 0), np.pi / 2)), radius=R, half_height=HH, cfg=oc)
    elif obj == "bar10": b.add_shape_box(body, hx=R, hy=35 * MM, hz=R, cfg=oc)  # the hand tasks' 10 mm square bar, 70 mm long, along y
    else: b.add_shape_box(body, hx=R, hy=R, hz=R, cfg=oc)
    pb = -1
    if PAD_BODY == "fixed":  # pad and backing on a body welded to the world, as the hand's pads sit on links
        pb = b.add_body(xform=wp.transform((0, 0, 0), wp.quat_identity()))
        b.body_mass[pb] = 1.0; b.body_inv_mass[pb] = 1.0
        b.body_inertia[pb] = wp.mat33(1e-3, 0, 0, 0, 1e-3, 0, 0, 0, 1e-3); b.body_inv_inertia[pb] = wp.mat33(1e3, 0, 0, 0, 1e3, 0, 0, 0, 1e3)
        b.add_joint_fixed(-1, pb)
    backing_shape = add_pad(b, profile, cfg, hydro, pb, narrow_backing)
    m_ = mass
    if inertia is not None: Ix = Iy = Iz = inertia
    elif train and obj == "cylinder":  # solid cylinder, axis along the body's y (radius R, length 16 mm)
        Ix = Iz = m_ * (3 * R * R + (2 * HH) ** 2) / 12; Iy = m_ * R * R / 2
    elif train and obj == "flat": Ix = Iy = Iz = m_ * (2 * R) ** 2 / 6  # cube of side 2R
    elif train and obj == "bar10": Ix = m_ * ((70 * MM) ** 2 + (2 * R) ** 2) / 12; Iy = m_ * (2 * R) ** 2 / 6; Iz = Ix
    else: Ix = Iy = Iz = 0.4 * m_ * R * R  # sphere (and, in the "scene" model, every object)
    b.body_mass[body] = m_; b.body_inv_mass[body] = 1 / m_; b.body_inertia[body] = wp.mat33(Ix, 0, 0, 0, Iy, 0, 0, 0, Iz); b.body_inv_inertia[body] = wp.mat33(1 / Ix, 0, 0, 0, 1 / Iy, 0, 0, 0, 1 / Iz)
    if train: apply_train_attrs(b)
    mj = COLLISION == "mujoco" and not hydro
    opts = solver_opts(mode)
    if build_only: return b, opts, R, backing_shape
    model = b.finalize(); model.sit_obj_shape = 0; model.sit_backing_shape = backing_shape  # hydroelastic exists only in Newton's pipeline
    pipe = MujocoContacts() if mj else newton.CollisionPipeline(model, **(dict(sdf_hydroelastic_config=hydro_config()) if hydro else {}))
    solver = newton.solvers.SolverMuJoCo(model, **opts)
    return model, pipe, solver, R

def indent(profile, case, mode, ke=None, dt=1 / 240, sub=None, hold=90):
    ke = (TRAIN_KE if CONTACT_MODEL == "train" else KE0) if ke is None else ke
    sub = SUBSTEPS if sub is None else sub
    obj, loads, y_off, yaw = CASES[case]
    model, pipe, solver, R = scene(profile, obj, mode, ke, yaw, y_off)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts(); out = []; t0 = time.perf_counter()
    surf = None
    for F in loads:
        zs, ns = [], []
        for i in range(hold):
            for _ in range(sub):
                q_ = s0.body_q.numpy()[0]; v_ = s0.body_qd.numpy()[0]; fl = -LAT_K * (q_[:2] - np.array([0.0, y_off])) - LAT_C * v_[:2]
                s0.clear_forces(); s0.body_f.assign(np.array([[fl[0], fl[1], -F, 0, 0, 0]], np.float32))
                pipe.collide(s0, con); solver.step(s0, s1, ctl, con, dt / sub); s0, s1 = s1, s0
            zs.append(s0.body_q.numpy()[0][2]); ns.append(int(solver.mjw_data.nacon.numpy()[0]))
        z = np.array(zs[-30:])
        if not np.isfinite(z).all() or abs(z.mean()) > 0.05: out.append(None); break
        out.append({"F": F, "z_mm": float(z.mean() * 1e3), "std_mm": float(z.std() * 1e3), "contacts": float(np.median(ns[-30:]))})
    return {"points": out, "wall_s": time.perf_counter() - t0, "R_mm": R * 1e3}

def surface_height(profile, y_off):  # the undeformed surface height under the object centre [mm], for depth
    if profile is None or isinstance(profile, str): return 0.0  # W: the nominal face (crest tops), the same reference for P and H
    if profile.ellipse_mm or profile.across_width or profile.dome:
        hz = HALF[2]; y = abs(y_off)
        if profile.ellipse_mm:
            b_ = profile.ellipse_mm * MM; return float(min(2 * HALF[1], b_ * np.sqrt(max(0.0, 1 - (y / hz) ** 2))) - 2 * HALF[1]) * 1e3
        cw = profile.crown_mm if profile.across_width else profile.crown_wid_mm
        return float(ci.contact_face_height(np.array([y]), hz, HALF[1], cw * MM)[0] - HALF[1]) * 1e3
    return 0.0

def depths(r, profile, case):
    obj, loads, y_off, yaw = CASES[case]; top = surface_height(profile, y_off)
    R = r["R_mm"]; d = []
    for p in r["points"] + [None] * (len(loads) - len(r["points"])):
        d.append(np.nan if p is None else (top + R) - (p["z_mm"] + 0.0) - (0.0 if obj != "flat" else 0.0))
    return d

if __name__ == "__main__":
    out = json.load(open(sys.argv[1])) if os.path.exists(sys.argv[1]) else {}
    only = sys.argv[2].split(",") if len(sys.argv) > 2 else None
    for pname, prof in PROFILES.items():
        if pname in out or (only and pname not in only): continue
        res = {"profile": None if prof is None else ("wave" if prof == "wave" else {"crown_mm": prof.crown_mm, "crown_wid_mm": prof.crown_wid_mm, "across_width": prof.across_width, "ellipse_mm": prof.ellipse_mm})}
        ref = {c: indent(prof, c, "hydro") for c in CASES}
        res["hydro"] = {c: {"depth_mm": depths(ref[c], prof, c), "contacts": [p["contacts"] if p else None for p in ref[c]["points"]]} for c in CASES}
        pd = {c: indent(prof, c, "point") for c in CASES}
        res["point_default"] = {c: {"depth_mm": depths(pd[c], prof, c), "contacts": [p["contacts"] if p else None for p in pd[c]["points"]]} for c in CASES}
        ke = KE0; ok = True
        target = res["hydro"]["sphere centre"]["depth_mm"][2]
        for it in range(5):
            r = indent(prof, "sphere centre", "point", ke=ke)
            d5 = depths(r, prof, "sphere centre")[2]
            if not np.isfinite(d5) or d5 <= 0 or not np.isfinite(target) or target <= 0: ok = False; break
            ke *= d5 / target
        res["ke_calibrated"] = ke if ok else None
        if ok:
            pc = {c: indent(prof, c, "point", ke=ke) for c in CASES}
            res["point_calibrated"] = {c: {"depth_mm": depths(pc[c], prof, c), "contacts": [p["contacts"] if p else None for p in pc[c]["points"]]} for c in CASES}
        for kind in ("point_default", "point_calibrated"):
            if kind not in res: continue
            errs = {}
            for c in CASES:
                a, b_ = np.array(res[kind][c]["depth_mm"]), np.array(res["hydro"][c]["depth_mm"])
                errs[c] = float(np.sqrt(np.nanmean((a - b_) ** 2))) if np.isfinite(a - b_).any() else None
            res[kind + "_rms_mm"] = errs
        out[pname] = res
        print(pname, "| ke cal", None if not ok else round(ke), "| default rms", {k: (None if v is None else round(v, 3)) for k, v in res["point_default_rms_mm"].items()},
              "| calibrated rms", {k: (None if v is None else round(v, 3)) for k, v in res.get("point_calibrated_rms_mm", {}).items()}, flush=True)
        json.dump(out, open(sys.argv[1], "w"), indent=1)
