"""The computations the compiled fast paths replaced, kept as they were, for
the tests to hold the fast paths to (``from oracles import ...``)."""

from __future__ import annotations

import numpy as np

from core.geometry.intervals import IntervalSet, disk_occluded_interval, segment_occluded_interval
from core.morphology.mechanism.linkage.model import _close_circles, _xz
from core.morphology.packaging.assembly import MARGIN_TOLERANCE_MM, Pair, _gap, _Posed
from core.morphology.packaging.shapes import separation, turn_points


def margins_by_pair(assembly, poses, packaging, pairs=None, snap=True):
    """``assembly.margins``, one pair at a time through ``_gap``."""

    pairs = (*assembly.layout.pairs, *assembly.layout.kept) if pairs is None else pairs
    posed = _Posed(assembly, poses)
    clearance = {"body": 0.0, "mcp": packaging.mcp_pad_clearance_mm, "touch": 0.0}
    result = {}
    for pair in pairs:
        margin = _gap(pair.first, pair.second, posed, packaging) - clearance[pair.clearance]
        result[pair.key] = np.where(np.abs(margin) < MARGIN_TOLERANCE_MM, 0.0, margin) if snap else margin
    return result


def sweep_pip(joint, q_pip_rad):
    """``FourBar.sweep_pip`` as numpy arrays."""

    from core.morphology.finger import turned

    q = np.asarray(q_pip_rad, dtype=float)
    a, ap = _xz(joint.a), _xz(joint.ap)
    bar = turned(_xz(joint.b) - _xz(joint.bp), -q)
    bp, count = _close_circles(ap - bar, a, np.linalg.norm(_xz(joint.b) - ap),
                               np.linalg.norm(_xz(joint.bp) - a), joint._flexion_branch)
    return joint._sweep(bp, bp + bar[:count])


def mcp_servo_gap_mm(packaging, pip_servo, mcp_samples_rad):
    """``Packaging.mcp_servo_gap_mm`` as numpy arrays: the turned outlines' edges, then the depth."""

    mcp = packaging.mcp_footprint()
    pip_outline, mcp_outline = pip_servo.outline, mcp.outline
    pip_edges = [turn_points(pip_outline, -q) for q in mcp_samples_rad]
    mcp_edges = [turn_points(mcp_outline, q) for q in mcp_samples_rad]
    start = np.concatenate(pip_edges)
    end = np.concatenate([np.roll(edge, -1, axis=0) for edge in pip_edges])
    to_mcp = float(mcp.distance_to_segments(start, end).min())
    start = np.concatenate(mcp_edges)
    end = np.concatenate([np.roll(edge, -1, axis=0) for edge in mcp_edges])
    gap = min(to_mcp, float(pip_servo.distance_to_segments(start, end).min()))
    if packaging.overlap_depth and gap <= MARGIN_TOLERANCE_MM:
        depth = float(separation(np.stack(pip_edges), np.broadcast_to(
            mcp_outline, (len(pip_edges), *mcp_outline.shape))).min())
        gap = min(gap, depth) if depth < 0.0 else gap
    return gap


def pip_servo_pad_gap_mm(finger, packaging):
    """``linkage.packaging.pip_servo_pad_gap_mm`` through the whole assembly, pair by pair."""

    from core.morphology.mechanism.linkage.packaging import assembly, reference_poses

    found = margins_by_pair(assembly(finger, packaging), reference_poses(finger), packaging,
                            [Pair("pip_servo", "proximal_pad", "touch")])
    return float(found[("pip_servo", "proximal_pad")][0])


def moved_mm(finger, packaging, b, bp, tip):
    """``linkage.motion._moved_mm`` as numpy arrays."""

    from core.morphology.mechanism.linkage.packaging import distal_pad_polygon

    corners = distal_pad_polygon(finger, packaging, b, tip)
    points = np.concatenate((b[:, None], bp[:, None], tip[:, None], corners), axis=1)
    return np.max(np.linalg.norm(np.diff(points, axis=0), axis=2), axis=1)


def face_occluded_set(face, outward_normal, *, segments=(), disks=()) -> IntervalSet:
    """``intervals.face_occluded_set`` in pure Python, one occluder at a time."""

    f = np.asarray(face, dtype=float)
    f0, f1 = f[0], f[1]
    occluded = IntervalSet.empty()
    for s0, s1 in segments:
        occluded = occluded.union(segment_occluded_interval(f0, f1, outward_normal, s0, s1))
    for center, radius in disks:
        occluded = occluded.union(disk_occluded_interval(f0, f1, outward_normal, center, radius))
    return occluded
