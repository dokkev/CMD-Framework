"""Numba kernels of the four-bar's motion, each one compiled pass over the
samples instead of dozens of numpy calls on short arrays:

- :func:`pip_sweep` (``FourBar.sweep_pip``): the circles closed, the joint
  angles unwrapped, the transmission margins and the bars' crossing;
- :func:`moved_mm` (``motion._moved_mm``): how far the distal body moves
  from each sample to the next.

The arithmetic is the array forms' in their order (``model._close_circles``,
``model._sweep``, ``np.unwrap``, ``model.bar_crossings``); the results match
them bit for bit (``tests/oracles.py``, ``tests/test_linkage_study.py``).
"""

from __future__ import annotations

import math

import numpy as np
from numba import njit


@njit(cache=True, inline="always", error_model="numpy")
def _angle(rx, rz, cx, cz):
    """``model._rotation``'s angle, before unwrapping."""

    return math.atan2(rx * cz - rz * cx, rx * cx + rz * cz)


@njit(cache=True)
def _unwrap(p):
    """``np.unwrap`` (period 2 pi) of a 1-D array, in place."""

    total = 0.0
    previous = p[0] if len(p) else 0.0
    for i in range(1, len(p)):
        current = p[i]
        dd = current - previous
        correction = 0.0
        if not abs(dd) < math.pi:
            ddmod = (dd + math.pi) % (2.0 * math.pi) - math.pi
            if ddmod == -math.pi and dd > 0.0:
                ddmod = math.pi
            correction = ddmod - dd
        total += correction
        p[i] = current + total
        previous = current


@njit(cache=True, inline="always", error_model="numpy")
def _margin(fx, fz, sx, sz):
    angle = abs(math.atan2(fx * sz - fz * sx, fx * sx + fz * sz))
    return min(angle, math.pi - angle)


@njit(cache=True, error_model="numpy")  # a division by 0 gives inf/NaN, as the arrays did
def pip_sweep(q, a, ap, b_ref, bp_ref, moving_radius, fixed_radius, branch, tolerance):
    """``FourBar.sweep_pip``'s arrays at the PIP angles ``q`` (up to the first
    sample that does not close): ``bp``, ``b`` ``(n, 2)`` and, ``(9, n)``,
    the PIP, driver, DIP, distal and servo angles, the margins at ``B`` and
    ``B'`` and the crossing's ``x`` and ``z``."""

    count = len(q)
    vx, vz = b_ref[0] - bp_ref[0], b_ref[1] - bp_ref[1]
    bp = np.empty((count, 2))
    b = np.empty((count, 2))
    moving_squared, fixed_squared = moving_radius * moving_radius, fixed_radius * fixed_radius
    n = count
    for i in range(count):
        c, s = math.cos(-q[i]), math.sin(-q[i])
        bar_x, bar_z = c * vx - s * vz, s * vx + c * vz
        mx, mz = ap[0] - bar_x, ap[1] - bar_z
        dx, dz = a[0] - mx, a[1] - mz
        distance = math.sqrt(dx * dx + dz * dz)
        along = (moving_squared - fixed_squared + distance * distance) / (2.0 * distance)
        height_squared = moving_squared - along * along
        if height_squared < -tolerance:
            n = i
            break
        ux, uz = dx / distance, dz / distance
        height = math.sqrt(max(height_squared, 0.0))
        x = mx + along * ux + branch * height * -uz
        z = mz + along * uz + branch * height * ux
        bp[i, 0], bp[i, 1] = x, z
        b[i, 0], b[i, 1] = x + bar_x, z + bar_z
    bp, b = bp[:n], b[:n]
    out = np.empty((9, n))
    driver, distal, servo = out[1], out[3], out[4]
    for i in range(n):
        driver[i] = _angle(bp_ref[0] - a[0], bp_ref[1] - a[1], bp[i, 0] - a[0], bp[i, 1] - a[1])
        distal[i] = _angle(b_ref[0] - bp_ref[0], b_ref[1] - bp_ref[1], b[i, 0] - bp[i, 0], b[i, 1] - bp[i, 1])
        servo[i] = _angle(b_ref[0] - ap[0], b_ref[1] - ap[1], b[i, 0] - ap[0], b[i, 1] - ap[1])
    _unwrap(driver)
    _unwrap(distal)
    _unwrap(servo)
    for i in range(n):
        driver[i] = -driver[i]
        servo[i] = -servo[i]
        out[2, i] = -(distal[i] + driver[i])  # q_dip
        out[0, i] = driver[i] + out[2, i]  # q_pip
        out[5, i] = _margin(ap[0] - b[i, 0], ap[1] - b[i, 1], bp[i, 0] - b[i, 0], bp[i, 1] - b[i, 1])
        out[6, i] = _margin(a[0] - bp[i, 0], a[1] - bp[i, 1], b[i, 0] - bp[i, 0], b[i, 1] - bp[i, 1])
        # bar_crossings: the lines A-B' and A'-B
        fx, fz = bp[i, 0] - a[0], bp[i, 1] - a[1]
        sx, sz = b[i, 0] - ap[0], b[i, 1] - ap[1]
        det = fx * -sz - fz * -sx
        if abs(det) < 1e-9:
            out[7, i], out[8, i] = np.nan, np.nan
        else:
            gx, gz = ap[0] - a[0], ap[1] - a[1]
            t = (gx * -sz - gz * -sx) / det
            out[7, i], out[8, i] = a[0] + t * fx, a[1] + t * fz
    return bp, b, out


@njit(cache=True)
def moved_mm(b, bp, tip, local, axis):
    """``motion._moved_mm``: the most any of ``B``,
    ``B'``, ``C`` and the distal pad's corners (``local``, posed at ``B``
    along ``axis``, as ``packaging._posed``) moves from each sample to the next."""

    n, m = b.shape[0], local.shape[0]
    out = np.empty(max(n - 1, 0))
    px = np.empty(3 + m)
    pz = np.empty(3 + m)
    for i in range(n):
        x = np.empty(3 + m)
        z = np.empty(3 + m)
        x[0], z[0], x[1], z[1], x[2], z[2] = b[i, 0], b[i, 1], bp[i, 0], bp[i, 1], tip[i, 0], tip[i, 1]
        ex, ez = axis[i, 0], axis[i, 1]
        for k in range(m):
            x[3 + k] = b[i, 0] + local[k, 0] * ex + local[k, 1] * -ez
            z[3 + k] = b[i, 1] + local[k, 0] * ez + local[k, 1] * ex
        if i > 0:
            most = -np.inf
            for k in range(3 + m):
                dx, dz = x[k] - px[k], z[k] - pz[k]
                most = max(most, math.sqrt(dx * dx + dz * dz))
            out[i - 1] = most
        px[:], pz[:] = x, z
    return out
