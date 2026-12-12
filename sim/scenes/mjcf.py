"""Native MJCF for a coupon scene (CPU MuJoCo and MuJoCo-Warp, no Newton conversion).

Pad geoms are named ``pad_<i>`` in the order :func:`collision_shapes` returns them, the backing ``backing``, the
object's geom ``obj`` on body ``obj``. Hulls become mesh assets with their vertices in the shape frame; MuJoCo
recentres a mesh in its own frame and moves the geom to match, so world placement is unchanged.
"""

from __future__ import annotations

import numpy as np

import scenes  # noqa: F401
from core.contact_surface import collision_shapes

from scenes.coupon import CouponScene


def _v(a) -> str:
    return " ".join(f"{float(x):.9g}" for x in np.ravel(a))


def to_mjcf(scene: CouponScene) -> str:
    p = scene.physics; c = scene.pad
    assets, pad_geoms = [], []
    pad_attr = f'friction="{p.pad_mu} {p.torsional_m} 0.0001" condim="{p.condim_pad_object}"'
    _pad_geoms(c, "", pad_attr, assets, pad_geoms)
    bx, by, bz = scene.backing_half_extents()
    backing_attr = f'friction="{p.rigid_mu} {p.torsional_m} 0.0001" condim="{p.condim_rigid}"'
    top, actuator = "", ""
    if scene.opposing:  # the same pad, face down, on a body free in x (driven) and z (loaded)
        tg = []; _pad_geoms(c, "top_", pad_attr, assets, tg)
        top = f"""<body name="top" pos="0 0 {scene.top_z:.9g}" quat="0 1 0 0">
      <joint name="top_x" type="slide" axis="1 0 0"/><joint name="top_z" type="slide" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="{scene.top_mass}" diaginertia="1e-4 1e-4 1e-4"/>
      {''.join(tg)}
      <geom name="top_backing" type="box" size="{_v((bx, by, bz))}" pos="0 0 {scene.backing_centre_z():.9g}" {backing_attr}/>
    </body>"""
        actuator = f'<actuator><position name="top_px" joint="top_x" kp="{scene.top_kp}" kv="{scene.top_kv}"/></actuator>'

    o = scene.obj
    z0 = scene.obj_z if scene.obj_z is not None else o.bottom_offset() + o.gap_above
    if o.kind == "sphere":
        ogeom = f'type="sphere" size="{_v(o.size)}"'
    elif o.kind == "cylinder":
        ogeom = f'type="cylinder" size="{_v(o.size)}" euler="90 0 0"'
    else:
        ogeom = f'type="box" size="{_v(o.size)}"'
    inertia = "" if o.inertia is None else f'<inertial pos="0 0 0" mass="{o.mass}" diaginertia="{_v(o.inertia)}"/>'
    mass = "" if o.inertia is not None else f'mass="{o.mass}"'
    joints = {"free": '<freejoint name="free"/>',
              "slides": '<joint name="x" type="slide" axis="1 0 0"/><joint name="y" type="slide" axis="0 1 0"/><joint name="z" type="slide" axis="0 0 1"/>',
              "z_only": '<joint name="z" type="slide" axis="0 0 1"/>',
              "prescribed_x": '<joint name="x" type="slide" axis="1 0 0"/><joint name="z" type="slide" axis="0 0 1"/>',
              "prescribed_x_roll": '<joint name="x" type="slide" axis="1 0 0"/><joint name="z" type="slide" axis="0 0 1"/><joint name="ry" type="hinge" axis="0 1 0"/>'}[scene.fixture]
    if scene.fixture.startswith("prescribed_x"):
        actuator = f'<actuator><velocity name="vx" joint="x" kv="{scene.actuator_kv}"/></actuator>'
    return f"""<mujoco model="coupon_{c.pad_id}">
  <option timestep="{p.dt}" integrator="{p.integrator}" cone="{p.cone}" impratio="{p.impratio}" solver="{p.solver}" iterations="{p.iterations}" tolerance="{p.tolerance}">
    <flag multiccd="{'enable' if p.multiccd else 'disable'}"/>
  </option>
  <default><geom solref="{p.timeconst_s} {p.dampratio}" solimp="{_v(p.solimp)}" margin="{p.margin}" gap="{p.gap}"/></default>
  <asset>{''.join(assets)}</asset>
  <worldbody>
    {''.join(pad_geoms)}
    <geom name="backing" type="box" size="{_v((bx, by, bz))}" pos="0 0 {scene.backing_centre_z():.9g}" {backing_attr}/>
    {top}
    <body name="obj" pos="{scene.obj_xy[0]:.9g} {scene.obj_xy[1]:.9g} {z0:.9g}" euler="{o.tilt_deg} 0 {o.yaw_deg}">
      {joints}{inertia}
      <geom name="obj" {ogeom} {mass} friction="{p.object_mu} {p.torsional_m} 0.0001" condim="{p.condim_pad_object}"/>
    </body>
  </worldbody>
  {actuator}
</mujoco>
"""


def _pad_geoms(spec, prefix: str, attr: str, assets: list, geoms: list) -> None:
    """The pad's collision shapes as geoms named ``<prefix>pad_<i>`` (meshes ``<prefix>pad_mesh_<i>``)."""
    for i, s in enumerate(collision_shapes(spec)):
        common = f'name="{prefix}pad_{i}" pos="{_v(s.pos)}" quat="{_v(s.quat)}" {attr}'
        if s.kind == "box":
            geoms.append(f'<geom {common} type="box" size="{_v(s.size)}"/>')
        elif s.kind == "sphere":
            geoms.append(f'<geom {common} type="sphere" size="{_v(s.size)}"/>')
        else:
            assets.append(f'<mesh name="{prefix}pad_mesh_{i}" vertex="{_v(s.vertices)}"/>')
            geoms.append(f'<geom {common} type="mesh" mesh="{prefix}pad_mesh_{i}"/>')


def pad_geom_ids(model) -> list[int]:
    import mujoco
    return [model.geom(i).id for i in range(model.ngeom) if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or "").startswith("pad_")]
