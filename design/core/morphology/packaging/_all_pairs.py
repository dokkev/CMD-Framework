"""An assembly's checked pairs in one kernel call (``_kernels.pair_margins``).

``assembly.margins`` asks :func:`plan` which of its pairs the kernel takes
and how, then :func:`kernel_margins` for their margins; the pairs the kernel
does not take (bars, the palm's fixed parts, two footprints) stay with
``assembly._gap``. A pair the kernel takes gives the same numbers as ``_gap``
(the kernel's helpers are the one-pair kernels'; ``tests/test_collision_reference.py``).

Three things are made once and reused:

- a :class:`PartTable` per layout: its parts by shape, the kernel's indices;
- a :class:`PairPlan` per pair list: each pair's kind and parts, in ``_gap``'s order;
- the parts' arrays per assembly (one design), kept on the assembly.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

import numpy as np

from core.morphology.packaging import _kernels
from core.morphology.packaging import gaps as _gaps
from core.morphology.packaging.assembly import (
    _RANK,
    PALM,
    Assembly,
    Disk,
    Footprint,
    Pair,
    Polygon,
    Poses,
)
from core.morphology.packaging.hardware import MARGIN_TOLERANCE_MM, Packaging
from core.morphology.packaging.shapes import _APART_MM

_KINDS = {(Polygon, Polygon): _kernels.POLY_POLY, (Polygon, Disk): _kernels.POLY_DISK,
          (Polygon, Footprint): _kernels.POLY_FOOT, (Disk, Disk): _kernels.DISK_DISK,
          (Disk, Footprint): _kernels.DISK_FOOT}
"""The kernel's kind of two parts of different bodies, by their shapes in ``_gap``'s order."""


@dataclass(frozen=True)
class PartTable:
    """A layout's parts by shape, in its parts' order: the kernel's indices of them."""

    polygons: tuple[str, ...]
    disks: tuple[str, ...]
    feet: tuple[str, ...]
    points: tuple[str, ...]
    """The points the disks sit on."""
    disk_point: np.ndarray
    """Each disk's point, by its index in :attr:`points`."""

    @classmethod
    def of(cls, assembly: Assembly) -> PartTable:
        shapes = assembly.shapes
        names = [part.name for part in assembly.layout.parts]
        polygons = tuple(name for name in names if isinstance(shapes[name], Polygon))
        disks = tuple(name for name in names if isinstance(shapes[name], Disk))
        feet = tuple(name for name in names if isinstance(shapes[name], Footprint))
        points = tuple(dict.fromkeys(shapes[name].at for name in disks))
        return cls(polygons, disks, feet, points,
                   np.array([points.index(shapes[name].at) for name in disks] or [0], dtype=np.int64))

    def index(self, name: str, shape) -> int:
        listed = self.polygons if isinstance(shape, Polygon) else self.disks if isinstance(shape, Disk) else self.feet
        return listed.index(name)


@dataclass(frozen=True)
class PairPlan:
    """How the kernel takes a pair list: each pair's row (``-1``: ``_gap``
    takes it) and, per row, its kind, its parts' indices (``-1``: none) and
    whether its parts are of different bodies (broad-phased)."""

    row_of: tuple[int, ...]
    kinds: np.ndarray
    firsts: np.ndarray
    seconds: np.ndarray
    broads: np.ndarray
    clearances: tuple[str, ...]
    """Each row's clearance (``Pair.clearance``)."""
    bodies: tuple[str, ...]
    """The moving bodies the polygons are posed by."""
    poly_body: np.ndarray
    """Each polygon's body, by its index in :attr:`bodies` (``-1``: fixed)."""
    points: tuple[int, ...]
    """The table's points the rows' disks sit on (the poses' others are not read)."""
    palm: str | None
    """The palm's part, if a moving polygon is checked against it."""


_PLANS: dict = {}
"""Tables and plans, by their layout's identity (each held with its layout)."""


def plan(assembly: Assembly, poses: Poses, pairs: tuple[Pair, ...]) -> tuple[PairPlan, PartTable]:
    """The plan of ``pairs`` and the table it indexes, made once per layout,
    pair list, moving bodies and parts' shapes (and disks' points)."""

    layout = assembly.layout
    moving = tuple(sorted(poses.origin))
    # What the table and the plan read of the parts: each one's shape, and the point a disk sits on.
    shapes = tuple((type(shape), shape.at if isinstance(shape, Disk) else None)
                   for shape in (assembly.shapes[part.name] for part in layout.parts))
    key = (id(layout), pairs, moving, shapes)
    found = _PLANS.get(key)
    if found is None or found[0] is not layout:
        if len(_PLANS) > 256:
            _PLANS.clear()
        table = _held((id(layout), shapes), layout, lambda: PartTable.of(assembly))
        found = _PLANS[key] = (layout, (_make_plan(assembly, table, moving, pairs), table))
    return found[1]


def _held(key, layout, make):
    found = _PLANS.get(key)
    if found is None or found[0] is not layout:
        found = _PLANS[key] = (layout, make())
    return found[1]


def _make_plan(assembly: Assembly, table: PartTable, moving: tuple[str, ...], pairs: tuple[Pair, ...]) -> PairPlan:
    layout, shapes = assembly.layout, assembly.shapes
    body = lambda name: layout.part(name).body  # noqa: E731
    points: set[int] = set()

    def index(name: str) -> int:
        found = table.index(name, shapes[name])
        if isinstance(shapes[name], Disk):
            points.add(int(table.disk_point[found]))
        return found

    row_of, rows, palm = [], [], None
    for pair in pairs:
        first, second = pair.first, pair.second
        if body(second) == PALM:  # _gap's order: the palm first, else by rank
            first, second = second, first
        if body(first) == PALM:
            takes = isinstance(shapes[second], Polygon) and body(second) in moving and palm in (None, first)
            kind = _kernels.PALM_POLY if takes else None
            if takes:
                palm, first, second = first, second, None
        else:
            if _RANK[type(shapes[first])] > _RANK[type(shapes[second])]:
                first, second = second, first
            kind = _KINDS.get((type(shapes[first]), type(shapes[second])))
        if kind is None:
            row_of.append(-1)
            continue
        row_of.append(len(rows))
        rows.append((kind, index(first), -1 if second is None else index(second),
                     second is not None and body(first) != body(second), pair.clearance))
    kinds, firsts, seconds, broads, clearances = zip(*rows) if rows else ((), (), (), (), ())
    bodies = tuple(dict.fromkeys(body(name) for name in table.polygons if body(name) in moving))
    poly_body = [bodies.index(body(name)) if body(name) in moving else -1 for name in table.polygons]
    return PairPlan(tuple(row_of), np.array(kinds, dtype=np.int64), np.array(firsts, dtype=np.int64),
                    np.array(seconds, dtype=np.int64), np.array(broads, dtype=np.bool_), tuple(clearances),
                    bodies, np.array(poly_body or [-1], dtype=np.int64), tuple(sorted(points)), palm)


def _padded(rows: list[np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    """``(k, 2)`` point lists as one ``(len, longest, 2)`` array (a zero row if
    none) and their lengths."""

    longest = max((len(row) for row in rows), default=1)
    out = np.zeros((max(len(rows), 1), longest, 2))
    for index, row in enumerate(rows):
        out[index, :len(row)] = row
    return out, np.array([len(row) for row in rows] or [0], dtype=np.int64)


def _part_arrays(assembly: Assembly, table: PartTable) -> tuple:
    """The assembly's parts in ``table``'s order, as the kernel takes them
    (made once per assembly, kept on it)."""

    found = assembly.__dict__.get("_kernel_parts")
    if found is not None and found[0] is table:
        return found[1]
    shapes = assembly.shapes
    poly_local, poly_size = _padded([np.asarray(shapes[name].points, dtype=float) for name in table.polygons])
    disk_radius = np.array([float(shapes[name].radius_mm) for name in table.disks] or [0.0])
    footprints = [shapes[name].footprint for name in table.feet]
    foot_outline, foot_size = _padded([np.asarray(footprint.outline, dtype=float) for footprint in footprints])
    feet = np.array([footprint.kernel_arguments() for footprint in footprints] or [np.zeros(10)])
    arrays = (poly_local, poly_size, table.disk_point, disk_radius, feet, foot_outline, foot_size)
    object.__setattr__(assembly, "_kernel_parts", (table, arrays))
    return arrays


def kernel_margins(pairs: PairPlan, table: PartTable, assembly: Assembly, poses: Poses, packaging: Packaging,
                   clearance: Mapping[str, float], snap: bool) -> np.ndarray:
    """The plan's rows' margins at the poses' samples, ``(rows, count)``."""

    count = poses.count
    poly_local, poly_size, disk_point, disk_radius, feet, foot_outline, foot_size = _part_arrays(assembly, table)
    if pairs.palm is not None and assembly.shapes[pairs.palm] != Footprint(packaging.mcp_footprint()):
        raise ValueError("the palm holds the packaging's MCP servo only")
    points = np.full((max(len(table.points), 1), count, 2), np.nan)
    for q in pairs.points:
        points[q] = poses.points[table.points[q]]
    origins = np.empty((max(len(pairs.bodies), 1), count, 2))
    axes = np.empty_like(origins)
    for b, name in enumerate(pairs.bodies):
        origins[b], axes[b] = poses.origin[name], poses.axis[name]
    clearances = np.array([clearance[name] for name in pairs.clearances], dtype=float)
    return _kernels.pair_margins(
        pairs.kinds, pairs.firsts, pairs.seconds, pairs.broads, clearances, bool(snap), MARGIN_TOLERANCE_MM,
        _gaps.EXACT_BAND_MM, bool(packaging.overlap_depth), _APART_MM,
        poly_local, poly_size, pairs.poly_body, origins, axes, points, disk_point, disk_radius,
        feet, foot_outline, foot_size,
        *(_NO_MCP if pairs.palm is None else _gaps.mcp_setup(packaging, poses.mcp_samples_rad)))


_NO_MCP = (np.zeros(15), np.zeros((6, 1)), np.zeros(3, dtype=np.int64), np.zeros((1, 2)))
"""The MCP servo's place in the kernel's arguments when no pair is checked against the palm (not read)."""
