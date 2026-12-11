"""Coupon scenes built from the pad geometry SSoT (``design/core/contact_surface``) for several engines.

- :mod:`scenes.physics`  — simulator-side contact parameters (owned by ``sim/``, not by the pad's design).
- :mod:`scenes.coupon`   — a coupon scene: one pad spec, its backing, an object and a fixture.
- :mod:`scenes.mjcf`     — native MJCF for CPU MuJoCo and MuJoCo-Warp (no Newton conversion).
- :mod:`scenes.newton_pad` — places the same collision shapes on a Newton builder.

Exporters place the shapes :func:`core.contact_surface.collision_shapes` returns; they never generate geometry.
"""

import sys
from pathlib import Path

_DESIGN = Path(__file__).resolve().parents[2] / "design"
if str(_DESIGN) not in sys.path:
    sys.path.insert(0, str(_DESIGN))
