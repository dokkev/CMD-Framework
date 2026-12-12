"""Collision representations of a pad: lists of :class:`Shape` in the pad frame (m).

The hull generators are the ones the hand has used (``sim/isaaclab/.../contact_interface.py``: the arc, half-ellipse
and dome sections; ``sim/newton19/wave_pad.py``: the sine-wave crests; the SiT Study 2 scenes: bumps and split boxes),
moved here so every simulator reads the same shapes. Equality with those generators is tested in ``sim/scenes/tests``.
"""

from __future__ import annotations

import numpy as np

from core.contact_surface.spec import CollisionSpec, PadGeometry, PadSpec, Shape
from core.contact_surface.surface import bump_base_drop, bump_centres, wave_cells

MM = 1e-3


# ---- sections in the hand's pad-local frame (x length, y normal, z width; mid-plane at y = 0) ------------------------
def _face_height_local(x: np.ndarray, half_length: float, half_thickness: float, crown: float) -> np.ndarray:
    x = np.asarray(x, dtype=float)
    if crown <= 0.0:
        return np.full_like(x, half_thickness)
    radius = half_length**2 / (2.0 * crown) + crown / 2.0
    return half_thickness - (radius - np.sqrt(radius**2 - x**2))


def _section_polygon(hx, hy, hz, g: PadGeometry, segments: int) -> np.ndarray:
    half_span = hz if g.across_width else hx
    if g.profile == "ellipse":
        b = g.ellipse_mm * MM
        th = np.linspace(0.0, np.pi, segments * 2 + 3)[1:-1]
        top = np.stack([half_span * np.cos(th), np.minimum(2.0 * hy, b * np.sin(th)) - hy], axis=1)
        return np.vstack([[[-half_span, -hy], [half_span, -hy]], top])
    crown = g.crown_mm * MM if g.profile == "crown" else 0.0
    if crown <= 0.0:
        top = np.array([[half_span, hy], [-half_span, hy]])
    else:
        xs = np.linspace(half_span, -half_span, segments + 1)
        top = np.stack([xs, _face_height_local(xs, half_span, hy, crown)], axis=1)
    return np.vstack([[[-half_span, -hy], [half_span, -hy]], top])


def _dome_points(hx, hy, hz, crown_mm, crown_wid_mm, grid) -> np.ndarray:
    nx, nz = grid
    xs, zs = np.linspace(-hx, hx, nx), np.linspace(-hz, hz, nz)
    gx, gz = np.meshgrid(xs, zs, indexing="ij")
    along = hy - _face_height_local(gx, hx, hy, crown_mm * MM)
    across = hy - _face_height_local(gz, hz, hy, crown_wid_mm * MM)
    top = np.column_stack([gx.ravel(), (hy - along - across).ravel(), gz.ravel()])
    bottom = np.array([[sx * hx, -hy, sz * hz] for sx in (-1.0, 1.0) for sz in (-1.0, 1.0)])
    return np.vstack([top, bottom])


def section_points_local(half_extents, g: PadGeometry, c: CollisionSpec, dome_crowns=None) -> np.ndarray:
    """A single-hull pad's vertices in the hand's pad-local frame, exactly as the hand's generator produced them."""
    hx, hy, hz = (float(v) for v in half_extents)
    if g.profile == "dome" or dome_crowns is not None:
        cm, cw = dome_crowns if dome_crowns is not None else (g.crown_mm, g.crown_wid_mm)
        return _dome_points(hx, hy, hz, cm, cw, c.dome_grid)
    half_extrusion = hx if g.across_width else hz
    outline = _section_polygon(hx, hy, hz, g, c.segments)
    n = len(outline)
    points = np.vstack([np.column_stack([outline, np.full(n, -half_extrusion)]), np.column_stack([outline, np.full(n, half_extrusion)])])
    if g.across_width:
        points = points[:, [2, 1, 0]] * [-1.0, 1.0, 1.0]
    return points


def _local_to_pad(points: np.ndarray, hy: float) -> np.ndarray:
    """Hand pad-local (x, y normal, z width) to the pad frame (x, y width, z normal), the face's top at z = 0."""
    p = np.asarray(points, float)[:, [0, 2, 1]].copy()
    p[:, 2] -= hy
    p[:, 2] -= p[:, 2].max()
    return p


# ---- representations ------------------------------------------------------------------------------------------------
def uv_sphere(r: float, segments: int) -> np.ndarray:
    """Vertices of a latitude-longitude sphere mesh (``segments`` longitudes, segments // 2 latitude bands, poles on z),
    on the sphere of radius r: its convex hull lies inside the sphere, at most r (1 - cos(pi / segments)) inside."""
    n_lat = segments // 2
    th = np.pi * np.arange(1, n_lat) / n_lat; ph = 2 * np.pi * np.arange(segments) / segments
    T, P = np.meshgrid(th, ph, indexing="ij")
    ring = np.stack([np.sin(T) * np.cos(P), np.sin(T) * np.sin(P), np.cos(T)], -1).reshape(-1, 3)
    return r * np.vstack([[0, 0, 1], ring, [0, 0, -1]])


def collision_shapes(spec: PadSpec) -> list[Shape]:
    g, c = spec.geometry, spec.collision
    L, W, T = g.length_mm * MM, g.width_mm * MM, g.thickness_mm * MM
    rep = c.representation
    if rep == "box":
        return [Shape("box", (0.0, 0.0, -T / 2), size=(L / 2, W / 2, T / 2))]
    if rep == "split_box":
        n = c.n_split; out = []
        for i in range(n):
            xa = -L / 2 + i * L / n
            out.append(Shape("box", (xa + L / (2 * n), 0.0, -T / 2), size=(L / (2 * n), W / 2, T / 2)))
        return out
    if rep == "hull":
        pts = section_points_local((L / 2, T / 2, W / 2), g, c)
        return [Shape("hull", (0.0, 0.0, 0.0), vertices=_local_to_pad(pts, T / 2))]
    if rep == "hull_array":  # wave: base at trough level + one dome hull per positive crest
        relief = 2 * g.amplitude_mm * MM
        base_h = T - relief
        out = [Shape("box", (0.0, 0.0, -relief - base_h / 2), size=(L / 2, W / 2, base_h / 2))]
        nx, ny, cx_mm, cy_mm = wave_cells(g)
        cx, cy = cx_mm * MM, cy_mm * MM
        crest_local = section_points_local((cx / 2, relief + 1e-7, cy / 2), g, c, dome_crowns=(relief / MM, relief / MM))
        crest = crest_local[:, [0, 2, 1]].copy(); crest[:, 2] -= crest[:, 2].max()
        for i in range(nx):
            for j in range(ny):
                if (i + j) % 2 == 0:
                    out.append(Shape("hull", (-L / 2 + (i + 0.5) * cx, -W / 2 + (j + 0.5) * cy, 0.0), vertices=crest.copy()))
        return out
    if rep in ("primitive_array", "sphere_hull_array"):  # bumps: base below the bump tops + sphere primitives (or meshes)
        rb, expo = g.bump_radius_mm * MM, g.relief_mm * MM
        if g.base_ellipse_mm > 0:  # curved base: a half-ellipse hull (C's section) of the base thickness, relief below the apexes
            from dataclasses import replace
            tb = g.thickness_mm - g.relief_mm
            bg = replace(g, profile="ellipse", thickness_mm=tb, ellipse_mm=max(g.base_ellipse_mm, tb), across_width=True)
            pts = section_points_local((L / 2, tb * MM / 2, W / 2), bg, CollisionSpec("hull", segments=c.segments))
            v = _local_to_pad(pts, tb * MM / 2); v[:, 2] -= expo
            out = [Shape("hull", (0.0, 0.0, 0.0), vertices=v)]
        else:
            out = [Shape("box", (0.0, 0.0, -expo - (T - expo) / 2), size=(L / 2, W / 2, (T - expo) / 2))]
        for x, y in bump_centres(g):
            pos = (x * MM, y * MM, -float(bump_base_drop(g, y)) * MM - rb)
            out.append(Shape("sphere", pos, size=(rb,)) if rep == "primitive_array" else Shape("hull", pos, vertices=uv_sphere(rb, c.segments)))
        return out
    raise ValueError(rep)
