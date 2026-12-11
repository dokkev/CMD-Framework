"""The CFL's motion and coverage (problem formulation A.4, A.5).

:func:`sweep_flexion` samples the PIP flexion ``q_2`` (the distal segment's
rotation relative to the proximal one) on a uniform grid from extension to
pi, as far as the four-bar closes. Per sample it reports whether the pose is
valid: no pad collides with another body's part, the distal pins clear the
PIP servo, the links (when they are capsules) clear the pads, and the
fingertip ``C`` stays ahead of the MCP (the palm). It also reports the
transmission angle at ``B'`` and the PIP servo's angle. ``core.evaluation``
turns these into ``F_motion``, ``q_max``, the transmission angle range and
``MA``.

:func:`coverage` evaluates the cylinder-based contact pad coverage at given
poses.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from core.evaluation import MotionSamples, PoseCoverage, common_length_mm, posed_finger_length_mm
from core.evaluation.motion import resample_between, uniform_samples_rad
from core.geometry import _occlusion_kernels as _occlusion
from core.geometry.intervals import IntervalSet
from core.morphology.finger import Finger
from core.morphology.mechanism.linkage import _kernels as _linkage
from core.morphology.mechanism.linkage.model import four_bar
from core.morphology.mechanism.linkage.packaging import (
    FIXED_MARGIN_PAIRS,
    PADS,
    LinkagePackaging,
    assembly,
    contact_faces,
    distal_pad_local,
    link_capsule_margins,
    poses,
)
from core.morphology.packaging.assembly import margins
from core.morphology.packaging.hardware import MARGIN_TOLERANCE_MM

TOUCH_MM = MARGIN_TOLERANCE_MM
"""Gaps above ``-TOUCH_MM`` count as touching, not overlapping: the packaging's one tolerance
(``tests/test_code_rules.py``)."""


@dataclass(frozen=True)
class MotionSettings:
    """How the flexion is sampled and what is checked along it (angles in radians)."""

    step_rad: float
    """The uniform ``q_2`` grid step."""
    transmission_angle_range_rad: tuple[float, float]
    mcp_samples_rad: Sequence[float] = (0.0,)
    """MCP flexions at which the pads must clear the MCP servo (the formulation holds ``q_1 = 0``)."""
    link_radius_mm: float | None = None
    """The links as capsules of this radius against the pads they are not
    mounted on (``None``: not checked)."""
    verify_step_rad: float | None = None
    """The finer step the motion between samples is checked on where a
    collision could hide (``None``: not checked)."""


@dataclass(frozen=True)
class LinkageMotion:
    """One CFL's sampled flexion (see :func:`sweep_flexion`)."""

    samples: MotionSamples
    b: np.ndarray
    bp: np.ndarray
    tip: np.ndarray
    least_margin_mm: np.ndarray
    """Least gap of the checked pairs at each sample (mm)."""
    reported_margin_mm: np.ndarray
    """As :attr:`least_margin_mm`, less the pairs whose gap the design does not set."""
    first_collision: str
    """The first pair that overlaps along the motion, ``"first/second"`` (``""``: none)."""

    @property
    def stop_reason(self) -> str:
        """What ends ``q_max``: ``"collision"``, ``"tip"`` (``C`` behind the MCP),
        ``"transmission"``, ``"closure"`` or ``"curl"`` (pi reached)."""

        q, valid, gamma_ok = self.samples.q_rad, self.samples.valid, self.samples.gamma_ok
        bad = np.flatnonzero(~(valid & gamma_ok))
        if not bad.size:
            return "curl" if q[-1] >= math.pi - 1e-9 else "closure"
        first = int(bad[0])
        if self.least_margin_mm[first] < -TOUCH_MM:
            return "collision"
        if self.tip[first, 0] < -TOUCH_MM:
            return "tip"
        return "transmission"


def _gaps(finger: Finger, packaging: LinkagePackaging, settings: MotionSettings,
          b: np.ndarray, bp: np.ndarray, tip: np.ndarray,
          only: Sequence[tuple[str, str]] | None = None) -> dict[tuple[str, str], np.ndarray]:
    """Every checked pair's gap at the posed samples: the pads against the other
    body's parts, the distal pins against the PIP servo and ``B`` against ``A``
    (when checked), the links as capsules; ``only`` those pairs, if given."""

    built = assembly(finger, packaging)
    checked = built.layout
    pairs = [*checked.pairs_with(PADS),
             *(pair for pair in (*(checked.pair(pin, "pip_servo") for pin in ("bp_pin", "b_pin")),
                                 checked.pair("a_pin", "b_pin")) if pair is not None)]
    if only is not None:
        wanted = set(only)
        pairs = [pair for pair in pairs if pair.key in wanted]
    found = margins(built, poses(finger, b, tip, bp, settings.mcp_samples_rad), packaging, pairs) if pairs else {}
    if settings.link_radius_mm is not None:
        capsules = link_capsule_margins(finger, packaging, b, tip, bp, settings.link_radius_mm)
        found.update(capsules if only is None else {pair: gap for pair, gap in capsules.items() if pair in wanted})
    return found


def _moved_mm(finger: Finger, packaging: LinkagePackaging, b: np.ndarray, bp: np.ndarray,
              tip: np.ndarray) -> np.ndarray:
    """How far the distal body's farthest points (``B``, ``B'``, ``C`` and the
    distal pad's corners) move from each sample to the next (mm)."""

    b, bp, tip = (np.ascontiguousarray(np.atleast_2d(v), dtype=float) for v in (b, bp, tip))
    axis = (tip - b) / finger.distal.end_mm  # the distal frame, as packaging._posed
    return _linkage.moved_mm(b, bp, tip, np.ascontiguousarray(distal_pad_local(finger, packaging), dtype=float),
                                     np.ascontiguousarray(axis))


def sweep_flexion(finger: Finger, packaging: LinkagePackaging, settings: MotionSettings) -> LinkageMotion:
    """Sample the flexion from extension to pi (as far as the four-bar closes) and check each pose."""

    joint = four_bar(finger)
    sweep = finger.sweep_pip(uniform_samples_rad(math.pi, settings.step_rad))
    count = len(sweep.q_pip_rad)
    q = np.asarray(sweep.q_pip_rad, dtype=float)
    b, bp, tip = sweep.b, sweep.bp, sweep.tip
    found = _gaps(finger, packaging, settings, b, bp, tip)
    if settings.verify_step_rad is not None and count > 1 and found:

        def gaps_at(inner: np.ndarray, pairs) -> dict[tuple[str, str], np.ndarray]:
            fine = finger.sweep_pip(inner)
            if not len(fine.q_pip_rad):  # closes at none of them
                return {pair: np.full(len(inner), -math.inf) for pair in pairs}
            gaps = _gaps(finger, packaging, settings, fine.b, fine.bp, fine.tip, pairs)
            if len(fine.q_pip_rad) < len(inner):  # the four-bar stops closing inside: a collision there
                gaps = {pair: np.concatenate((gap, np.full(len(inner) - len(gap), -math.inf)))
                        for pair, gap in gaps.items()}
            return gaps

        found = resample_between(q, found, _moved_mm(finger, packaging, b, bp, tip), settings.verify_step_rad,
                                 gaps_at)
    keys = list(found)
    stacked = np.stack(list(found.values())) if found else np.empty((0, count))
    least = stacked.min(axis=0) if found else np.full(count, math.inf)
    reported = [row for row, pair in enumerate(keys) if pair not in FIXED_MARGIN_PAIRS]
    reported_least = stacked[reported].min(axis=0) if reported else np.full(count, math.inf)
    # Each overlapping pair's first overlapping sample; the earliest names the collision.
    bad = stacked < -TOUCH_MM
    overlapping = [(int(np.argmax(bad[row])), "/".join(keys[row])) for row in np.flatnonzero(bad.any(axis=1))]
    first = min(overlapping)[1] if overlapping else ""
    valid = (least >= -TOUCH_MM) & (tip[:, 0] >= -TOUCH_MM)
    a = np.array((joint.a.x_mm, joint.a.z_mm))
    samples = MotionSamples(
        q_rad=q,
        valid=valid,
        theta_rad=np.asarray(sweep.servo_rad, dtype=float),
        gamma_rad=transmission_angle(a, bp, b),
        gamma_range_rad=settings.transmission_angle_range_rad,
    )
    return LinkageMotion(samples, b, bp, tip, least, reported_least, first)


def coverage(finger: Finger, packaging: LinkagePackaging, poses_rad: Sequence[float],
             include_linkage_occlusion: bool, bar_width_mm: float = 0.0,
             bar_sagitta_max_mm: float = 0.0) -> tuple[PoseCoverage, ...]:
    """The cylinder-based coverage at each pose (0 where the four-bar does not close);
    :func:`coverage_with_bars` without the bars' sagittas."""

    return coverage_with_bars(finger, packaging, poses_rad, include_linkage_occlusion, bar_width_mm,
                              bar_sagitta_max_mm)[0]


def coverage_with_bars(finger: Finger, packaging: LinkagePackaging, poses_rad: Sequence[float],
                       include_linkage_occlusion: bool, bar_width_mm: float = 0.0,
                       bar_sagitta_max_mm: float = 0.0,
                       driver_sagittas_mm: Sequence[float] | None = None,
                       bar_sagitta_dorsal_max_mm: float | None = None,
                       ) -> tuple[tuple[PoseCoverage, ...], tuple[float, float]]:
    """The cylinder-based coverage at each pose (0 where the four-bar does not close)
    and the sagittas of the bars ``A-B'`` and ``A'-B`` it was found with.

    With ``include_linkage_occlusion`` the crossing bars ``A-B'`` and ``A'-B``
    hide what they pass in front of on either face: each a line, or with
    ``bar_width_mm`` a capsule of that width about its centre line. With
    ``bar_sagitta_max_mm`` each bar may be a circular arc between its pins
    (rigid: one sagitta at every pose), each bar's sagitta the one on
    ``BAR_SAGITTA_STEP_MM``'s grid within the limit that hides the least of
    the faces over the poses (the straight bar on a tie). ``driver_sagittas_mm``:
    the sagittas ``A-B'`` may take (those clear of the PIP servo,
    :func:`driver_link_servo_clearance_mm`), the least hiding of them; none:
    the bar straight (the design fails the servo check anyway).
    ``bar_sagitta_dorsal_max_mm``: the dorsal side's own limit (:func:`bar_sagitta_limits`).
    """

    joint = four_bar(finger)
    sweep = finger.sweep_pip(np.asarray(poses_rad, dtype=float))
    a = np.array((joint.a.x_mm, joint.a.z_mm))
    ap = np.array((joint.ap.x_mm, joint.ap.z_mm))
    # The phalanges' structures (r_1,end, r_2,start): each reaches its pad's
    # inner end and holds its own pivot's housing, whichever is nearer the
    # joint, so the gap between them is never longer than |AB|.
    radius = packaging.pivot_radius_mm
    l1 = max(finger.proximal.end_mm, joint.a.x_mm + radius("a"))
    distal_from_b = min(finger.distal.start_mm, -radius("b"))  # along B -> C
    l2 = finger.distal.end_mm - distal_from_b
    posed = []
    for index in range(len(poses_rad)):
        if index >= len(sweep.q_pip_rad):
            posed.append(None)
            continue
        b, bp, tip = sweep.b[index], sweep.bp[index], sweep.tip[index]
        proximal_face, proximal_normal, distal_faces, distal_normals = contact_faces(finger, packaging, b, tip)
        faces = ((proximal_face, proximal_normal), (distal_faces[0], distal_normals[0]))
        posed.append((b, tip, faces, ((a, bp), (ap, b))))
    sagittas = (0.0, 0.0)
    if include_linkage_occlusion and max(bar_sagitta_max_mm, bar_sagitta_dorsal_max_mm or 0.0) > 0.0:
        bars_posed = [[(pose[2], pose[3][k]) for pose in posed if pose is not None] for k in range(2)]
        limits = [bar_sagitta_limits((start.x_mm, start.z_mm), (end.x_mm, end.z_mm), bar_sagitta_max_mm,
                                     bar_sagitta_dorsal_max_mm)
                  for start, end in ((joint.a, joint.bp), (joint.ap, joint.b))]  # A-B', A'-B
        sagittas = (_least_hiding_sagitta(bars_posed[0], bar_width_mm, limits[0])
                    if driver_sagittas_mm is None else
                    _least_hiding_of(bars_posed[0], bar_width_mm, driver_sagittas_mm),
                    _least_hiding_sagitta(bars_posed[1], bar_width_mm, limits[1]))
    elif driver_sagittas_mm is not None and driver_sagittas_mm and 0.0 not in driver_sagittas_mm:
        sagittas = (min(driver_sagittas_mm, key=abs), 0.0)  # bent only to clear the servo
    found = []
    for q, pose in zip(poses_rad, posed):
        if pose is None:
            found.append(PoseCoverage(float(q), 0.0, 0.0))
            continue
        b, tip, faces, bars = pose
        hidden = (IntervalSet(), IntervalSet())
        if include_linkage_occlusion:
            hidden = tuple(_bars_hidden(face, normal, bars, bar_width_mm, sagittas) for face, normal in faces)
        distal_start = b + distal_from_b * (tip - b) / finger.distal.end_mm
        found.append(PoseCoverage(
            float(q),
            common_length_mm(faces[0][0], faces[1][0], hidden),
            posed_finger_length_mm(l1, l2, (l1, 0.0), distal_start),
        ))
    return tuple(found), (float(sagittas[0]), float(sagittas[1]))


BAR_SAGITTA_STEP_MM = 1.0
"""The grid a curved bar's sagitta is chosen on (``coverage``)."""

ARC_SEGMENTS = 8
"""Straight pieces a curved bar is drawn with."""


def _least_hiding_sagitta(poses, width_mm: float, limits_mm: tuple[float, float]) -> float:
    """The sagitta on the grid within ``limits_mm`` (the most to the negative
    and to the positive side, :func:`bar_sagitta_limits`) with which one bar
    hides the least of the faces over ``poses`` (``(faces, bar)`` each); the
    straightest on a tie."""

    packed = _packed(poses)

    def hidden(sagitta: float) -> float:
        return _hidden_mm(packed, width_mm, sagitta)

    steps = {1.0: _steps(limits_mm[1]), -1.0: _steps(limits_mm[0])}
    straight = hidden(0.0)
    if straight <= 0.0 or not any(steps.values()):
        return 0.0
    # The side to bow it to: the one its full bow hides less on; then that
    # side's grid outward, stopping where nothing is hidden.
    ends = {sign: hidden(sign * count * BAR_SAGITTA_STEP_MM) for sign, count in steps.items() if count}
    sign = min(ends, key=ends.get)
    best, least = 0.0, straight
    for step in range(1, steps[sign] + 1):
        sagitta = sign * step * BAR_SAGITTA_STEP_MM
        value = ends[sign] if step == steps[sign] else hidden(sagitta)
        if value < least - 1e-9:
            best, least = sagitta, value
        if least <= 0.0:
            break
    return best


def _steps(limit_mm: float) -> int:
    return int(math.floor(limit_mm / BAR_SAGITTA_STEP_MM + 1e-9))


def bar_sagitta_limits(start, end, limit_mm: float, dorsal_limit_mm: float | None = None) -> tuple[float, float]:
    """The most a bar ``start -> end`` (in the extended pose) may bow to the
    negative and to the positive side (a positive sagitta bows it to its
    left): ``limit_mm`` both ways, but ``dorsal_limit_mm`` (if given) on the
    side toward ``+Z``, which is the left for a bar running toward ``+X``."""

    if dorsal_limit_mm is None:
        return (limit_mm, limit_mm)
    run = float(end[0]) - float(start[0])
    if run > 0.0:
        return (limit_mm, dorsal_limit_mm)
    if run < 0.0:
        return (dorsal_limit_mm, limit_mm)
    return (limit_mm, limit_mm)  # a bar along Z: neither side is dorsal


def _hidden_mm(poses, width_mm: float, sagitta: float) -> float:
    """How much of the faces one bar of ``sagitta`` hides over ``poses`` (``(faces, bar)``
    each, or :func:`_packed` ones, mm)."""

    packed = poses if isinstance(poses, _Packed) else _packed(poses)
    return _occlusion.bars_hidden_total(*packed, float(width_mm), float(sagitta), ARC_SEGMENTS)


class _Packed(tuple):
    """``poses`` (``(faces, bar)`` each) as the rows ``bars_hidden_total`` takes:
    each face's two ends and normal and its pose's bar's two ends."""


def _packed(poses) -> _Packed:
    rows = [(face, normal, bar) for faces, bar in poses for face, normal in faces]
    if not rows:
        empty = np.empty((0, 2))
        return _Packed((empty, empty, empty, empty, empty))
    face = np.array([np.asarray(face, dtype=float) for face, _, _ in rows])
    return _Packed((np.ascontiguousarray(face[:, 0]), np.ascontiguousarray(face[:, 1]),
                    np.array([np.asarray(normal, dtype=float) for _, normal, _ in rows]),
                    np.array([np.asarray(bar[0], dtype=float) for _, _, bar in rows]),
                    np.array([np.asarray(bar[1], dtype=float) for _, _, bar in rows])))


def _bars_hidden(face, normal, bars, width_mm: float, sagittas) -> IntervalSet:
    """What of ``face`` the ``bars`` (each with its sagitta) hide together
    (``face_occluded_set`` of their ``bar_occluders``, in the kernels)."""

    face, normal = np.asarray(face, dtype=float), np.asarray(normal, dtype=float)
    parts = [_occlusion.bar_hidden(face[0], face[1], normal, np.asarray(start, dtype=float),
                                 np.asarray(end, dtype=float), float(width_mm), float(sagitta), ARC_SEGMENTS)
             for (start, end), sagitta in zip(bars, sagittas)]
    merged = _occlusion.merge(np.concatenate(parts)) if parts else np.empty((0, 2))
    return IntervalSet(tuple((float(lo), float(hi)) for lo, hi in merged))


def _least_hiding_of(poses, width_mm: float, sagittas: Sequence[float]) -> float:
    """Of ``sagittas``, the one with which one bar hides the least of the faces
    over ``poses``; the straightest on a tie (0 when there are none)."""

    if not len(sagittas):
        return 0.0
    best, least = None, math.inf
    packed = _packed(poses)
    for value in sorted(sagittas, key=lambda v: (abs(v), v)):
        hidden = _hidden_mm(packed, width_mm, value)
        if hidden < least - 1e-9:
            best, least = value, hidden
    return float(best)


def sagitta_grid(limit_mm: float | tuple[float, float]) -> tuple[float, ...]:
    """The sagittas on ``BAR_SAGITTA_STEP_MM``'s grid within ``+-limit_mm``
    (or ``(negative, positive)`` limits), the straightest first."""

    negative, positive = (limit_mm, limit_mm) if isinstance(limit_mm, (int, float)) else limit_mm
    return tuple(sorted((k * BAR_SAGITTA_STEP_MM for k in range(-_steps(negative), _steps(positive) + 1)),
                        key=lambda v: (abs(v), v)))


def arc_points_many(start: np.ndarray, end: np.ndarray, sagitta_mm: float,
                    segments: int = ARC_SEGMENTS) -> np.ndarray:
    """:func:`arc_points` for many chords at once: ``(n, 2)`` ends to ``(n, segments + 1, 2)``
    points (each chord's two ends repeated along it for 0)."""

    start, end = np.atleast_2d(np.asarray(start, dtype=float)), np.atleast_2d(np.asarray(end, dtype=float))
    start, end = np.broadcast_arrays(start, end)
    t = np.linspace(0.0, 1.0, segments + 1)
    if sagitta_mm == 0.0:
        return start[:, None] + (end - start)[:, None] * t[None, :, None]
    chord = end - start
    length = np.maximum(np.linalg.norm(chord, axis=1), 1e-12)
    left = np.stack((-chord[:, 1], chord[:, 0]), axis=1) / length[:, None]
    radius = (length ** 2 / 4.0 + sagitta_mm ** 2) / (2.0 * abs(sagitta_mm))
    centre = (start + end) / 2.0 + left * (sagitta_mm - np.copysign(radius, sagitta_mm))[:, None]
    first, last = start - centre, end - centre
    a0, a1 = np.arctan2(first[:, 1], first[:, 0]), np.arctan2(last[:, 1], last[:, 0])
    sweep = (a1 - a0 + math.pi) % (2.0 * math.pi) - math.pi
    sweep = np.where(abs(sagitta_mm) > radius, sweep - np.copysign(2.0 * math.pi, sweep), sweep)
    angles = a0[:, None] + sweep[:, None] * t[None, :]
    return centre[:, None] + radius[:, None, None] * np.stack((np.cos(angles), np.sin(angles)), axis=2)


def driver_link_servo_clearance_mm(a: np.ndarray, bp: np.ndarray, footprint, width_mm: float,
                                   sagittas: Sequence[float]) -> dict[float, float]:
    """Per sagitta, the least clearance (mm) of the bar ``A-B'`` (an arc of that
    sagitta, ``width_mm`` wide) from the PIP servo's body over the posed ``B'``
    ``(n, 2)``, in the proximal frame (the servo's); negative: they overlap."""

    bp = np.atleast_2d(np.asarray(bp, dtype=float))
    if not len(bp):
        return {float(s): math.inf for s in sagittas}
    values = [float(s) for s in sagittas]
    distances = footprint.distance_to_arcs(np.asarray(a, dtype=float), bp, values, ARC_SEGMENTS)
    return {value: float(distance) - width_mm / 2.0 for value, distance in zip(values, distances)}


def arc_points(start, end, sagitta_mm: float, segments: int = ARC_SEGMENTS) -> np.ndarray:
    """Points along the circular arc from ``start`` to ``end`` whose middle is
    ``sagitta_mm`` off the chord, to its left (``start -> end``) when positive;
    the chord's two ends for 0."""

    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    chord = end - start
    length = float(np.linalg.norm(chord))
    if sagitta_mm == 0.0 or length == 0.0:
        return np.stack((start, end))
    left = np.array((-chord[1], chord[0])) / length
    radius = (length ** 2 / 4.0 + sagitta_mm ** 2) / (2.0 * abs(sagitta_mm))
    centre = (start + end) / 2.0 + left * (sagitta_mm - math.copysign(radius, sagitta_mm))
    first, last = start - centre, end - centre
    a0, a1 = math.atan2(first[1], first[0]), math.atan2(last[1], last[0])
    sweep = (a1 - a0 + math.pi) % (2.0 * math.pi) - math.pi  # the short way, as the sagitta < radius
    if abs(sagitta_mm) > radius:  # the long way (a sagitta past the semicircle)
        sweep -= math.copysign(2.0 * math.pi, sweep)
    angles = a0 + sweep * np.linspace(0.0, 1.0, segments + 1)
    return centre + radius * np.stack((np.cos(angles), np.sin(angles)), axis=1)


def _merged_occluders(parts) -> dict:
    segments = [part["segments"] for part in parts]
    centers = [part["disks"][0] for part in parts]
    radii = [part["disks"][1] for part in parts]
    return {"segments": np.concatenate(segments).reshape(-1, 2, 2) if segments else np.empty((0, 2, 2)),
            "disks": (np.concatenate(centers).reshape(-1, 2) if centers else np.empty((0, 2)),
                      np.concatenate(radii) if radii else np.empty(0))}


def bar_occluders(bars, width_mm: float, sagitta_mm: float = 0.0) -> dict:
    """``face_occluded_set``'s occluders for bars of ``width_mm`` (0: the lines
    themselves), each straight or an arc of ``sagitta_mm`` (``arc_points``):
    each piece's capsule as its two sides and its end disks, whose shadows
    together are the capsule's. As arrays: ``segments`` ``(n, 2, 2)``,
    ``disks`` (centres ``(m, 2)``, radii ``(m,)``)."""

    segments, centers = [], []
    for start, end in bars:
        points = arc_points(start, end, sagitta_mm)
        first, second = points[:-1], points[1:]
        if width_mm <= 0.0:
            segments.append(np.stack((first, second), axis=1))
            continue
        radius = width_mm / 2.0
        along = second - first
        length = np.linalg.norm(along, axis=1)
        keep = length > 0.0
        side = np.stack((-along[keep, 1], along[keep, 0]), axis=1) * (radius / length[keep])[:, None]
        segments.append(np.stack((first[keep] + side, second[keep] + side), axis=1))
        segments.append(np.stack((first[keep] - side, second[keep] - side), axis=1))
        centers.append(points)
    segments = np.concatenate(segments).reshape(-1, 2, 2) if segments else np.empty((0, 2, 2))
    centers = np.concatenate(centers).reshape(-1, 2) if centers else np.empty((0, 2))
    return {"segments": segments, "disks": (centers, np.full(len(centers), width_mm / 2.0))}


def servo_sense(finger: Finger, step_rad: float) -> float:
    """The sign of the PIP servo's rotation that flexes the PIP (``+1`` or ``-1``)."""

    return 1.0 if finger.sweep_servo([0.0, step_rad]).q_driver_rad[-1] >= 0.0 else -1.0


def transmission_angle(a: np.ndarray, bp: np.ndarray, b: np.ndarray) -> np.ndarray:
    """The transmission angle ``gamma`` at ``B'`` between ``B'->A`` and ``B'->B`` per sample, 0 to pi."""

    first, second = a - bp, b - bp
    cosine = np.sum(first * second, axis=1) / (np.linalg.norm(first, axis=1) * np.linalg.norm(second, axis=1))
    return np.arccos(np.clip(cosine, -1.0, 1.0))


__all__ = [
    "LinkageMotion",
    "MotionSettings",
    "TOUCH_MM",
    "coverage",
    "coverage_with_bars",
    "driver_link_servo_clearance_mm",
    "bar_sagitta_limits",
    "sagitta_grid",
    "servo_sense",
    "sweep_flexion",
    "transmission_angle",
]
