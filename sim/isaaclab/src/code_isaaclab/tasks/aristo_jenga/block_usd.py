# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""A Jenga block as a small USD (one rigid box), so MuJoCo contact parameters can be authored on its collider:
``mjc:solimp`` (constraint impedance; closer to 1 is harder, less creep of resting blocks under shear), ``mjc:priority``
(MuJoCo takes the friction of the higher-priority geom of a pair) and the friction itself (a UsdPhysics material)."""

from __future__ import annotations

from pathlib import Path


def write_block_usd(path: Path, size, mass: float, mu: tuple[float, float], solimp, priority: int,
                    rgb=(0.86, 0.70, 0.48)) -> Path:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    path = Path(path)
    if path.exists():
        return path
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp.usda")
    stage = Usd.Stage.CreateNew(str(tmp))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/block")
    stage.SetDefaultPrim(root.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(float(mass))
    cube = UsdGeom.Cube.Define(stage, "/block/collider")
    cube.CreateSizeAttr(1.0)
    cube.AddScaleOp().Set(Gf.Vec3d(*size))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*rgb)])
    prim = cube.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)
    prim.CreateAttribute("mjc:solimp", Sdf.ValueTypeNames.FloatArray).Set(list(map(float, solimp)))
    prim.CreateAttribute("mjc:priority", Sdf.ValueTypeNames.Int).Set(int(priority))
    mat = UsdShade.Material.Define(stage, "/block/material")
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(float(mu[0]))
    api.CreateDynamicFrictionAttr(float(mu[1]))
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")
    stage.GetRootLayer().Save()
    tmp.rename(path)
    return path
