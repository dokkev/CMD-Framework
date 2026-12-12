"""The intended physical contact face: its height in the pad frame [mm], 0 at the highest point."""

from __future__ import annotations

import math

import numpy as np

from core.contact_surface.spec import PadGeometry


def _arc_depth(s: np.ndarray, half_span: float, sagitta: float) -> np.ndarray:
    """How far a circular arc of the given sagitta lies below its middle at ``s`` [same unit]."""
    if sagitta <= 0.0:
        return np.zeros_like(s)
    r = half_span**2 / (2.0 * sagitta) + sagitta / 2.0
    return r - np.sqrt(r**2 - s**2)


def wave_cells(g: PadGeometry) -> tuple[int, int, float, float]:
    """The wave's cells fitted to the pad (as the hand's V1W): counts and sizes along x and y [mm]."""
    nx, ny = math.ceil(g.length_mm / (g.wavelength_mm / 2)), math.ceil(g.width_mm / (g.wavelength_mm / 2))
    return nx, ny, g.length_mm / nx, g.width_mm / ny


def bump_centres(g: PadGeometry) -> list[tuple[float, float]]:
    if g.arrangement == "explicit":
        return [(float(x), float(y)) for x, y in g.bump_centres_mm]
    x0, x1, y0, y1 = g.bump_grid_mm
    out = []
    for j, y in enumerate(np.arange(y0, y1 + 1e-6, g.pitch_mm)):
        shift = g.pitch_mm / 2 if (g.arrangement == "staggered" and j % 2 == 1) else 0.0
        for x in np.arange(x0 + shift, x1 + 1e-6, g.pitch_mm):
            out.append((float(x), float(y)))
    return out


def bump_base_drop(g: PadGeometry, y_mm) -> np.ndarray:
    """How far the bump envelope (apex surface) lies below z = 0 at y [mm]: 0 for a flat base; for a curved base the
    half-ellipse across the width of height base_ellipse_mm, truncated at the base's thickness."""
    y = np.asarray(y_mm, float)
    if g.base_ellipse_mm <= 0:
        return np.zeros_like(y)
    tb, hw = g.thickness_mm - g.relief_mm, g.width_mm / 2
    top = np.minimum(tb, g.base_ellipse_mm * np.sqrt(np.clip(1 - (y / hw) ** 2, 0, None)))
    return min(tb, g.base_ellipse_mm) - top


def face_height(g: PadGeometry, x_mm, y_mm) -> np.ndarray:
    """Height of the intended contact face [mm] at pad-frame points (x along the length, y across the width)."""
    x, y = np.broadcast_arrays(np.asarray(x_mm, float), np.asarray(y_mm, float))
    hl, hw, t = g.length_mm / 2, g.width_mm / 2, g.thickness_mm
    if g.profile == "flat":
        return np.zeros_like(x)
    if g.profile == "crown":
        s, half = (y, hw) if g.across_width else (x, hl)
        return -_arc_depth(s, half, g.crown_mm)
    if g.profile == "dome":
        return -_arc_depth(x, hl, g.crown_mm) - _arc_depth(y, hw, g.crown_wid_mm)
    if g.profile == "ellipse":
        s, half = (y, hw) if g.across_width else (x, hl)
        top = np.minimum(t, g.ellipse_mm * np.sqrt(np.clip(1 - (s / half) ** 2, 0, None)))
        return top - min(t, g.ellipse_mm)
    if g.profile == "wave":
        _, _, cx, cy = wave_cells(g)
        relief = 2 * g.amplitude_mm
        return relief * np.maximum(0.0, np.sin(np.pi * (x + hl) / cx) * np.sin(np.pi * (y + hw) / cy)) - relief
    if g.profile == "bump":
        r = g.bump_radius_mm
        h = -g.relief_mm - bump_base_drop(g, y)
        for cx, cy in bump_centres(g):
            d2 = (x - cx) ** 2 + (y - cy) ** 2
            apex = -float(bump_base_drop(g, cy))
            h = np.maximum(h, np.where(d2 < r * r, apex - r + np.sqrt(np.clip(r * r - d2, 0, None)), -np.inf))
        return h
    raise ValueError(g.profile)
