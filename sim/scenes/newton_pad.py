"""Place a pad spec's collision shapes on a Newton builder. Hydroelastic SDF resolution is a simulation property of
the representation, set here: single hulls at 64 (narrow band ±6 mm), the wave's small crest hulls at 32 (±3 mm), as
the SiT Study 2 scenes used."""

from __future__ import annotations

import numpy as np

import scenes  # noqa: F401
from core.contact_surface import PadSpec, collision_shapes

SDF = {"hull": dict(max_resolution=64, narrow_band_range=(-0.006, 0.006), margin=0.005),
       "hull_array": dict(max_resolution=32, narrow_band_range=(-0.003, 0.003), margin=0.002)}


def add_pad_shapes(builder, spec: PadSpec, cfg, hydro: bool, body: int = -1, sdf: dict | None = None) -> list[int]:
    """Add the pad's shapes to ``body`` (-1: static). ``cfg(kind, mesh=False)`` makes shape configs. ``sdf``: the hull
    meshes' ``build_sdf`` settings (default ``SDF`` for the representation). Returns the shape indices."""
    import newton
    import warp as wp
    from scipy.spatial import ConvexHull

    ids = []
    for s in collision_shapes(spec):
        xf = wp.transform(tuple(float(v) for v in s.pos), wp.quat(s.quat[1], s.quat[2], s.quat[3], s.quat[0]))
        if s.kind == "box":
            ids.append(builder.add_shape_box(body, xform=xf, hx=s.size[0], hy=s.size[1], hz=s.size[2], cfg=cfg("pad")))
        elif s.kind == "sphere":
            ids.append(builder.add_shape_sphere(body, xform=xf, radius=s.size[0], cfg=cfg("pad")))
        else:
            v = np.asarray(s.vertices, dtype=np.float64)
            m = newton.Mesh(v.astype(np.float32), ConvexHull(v).simplices.astype(np.int32).ravel())
            if hydro: m.build_sdf(**(sdf or SDF[spec.collision.representation]))
            ids.append(builder.add_shape_convex_hull(body, xform=xf, mesh=m, cfg=cfg("pad", mesh=True)))
    return ids
