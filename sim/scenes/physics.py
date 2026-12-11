"""Simulator contact parameters. These are simulation properties, not the pad's material: a silicone modulus is not a
MuJoCo contact stiffness. The training hand's model is ``pad13_condim4_v1``
(``sim/isaaclab/src/code_isaaclab/contact_model.py``)."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ContactModel:
    timeconst_s: float = 0.012
    dampratio: float = 1.0
    solimp: tuple[float, float, float, float, float] = (0.95, 0.99, 0.001, 0.5, 2.0)
    pad_mu: float = 1.3
    object_mu: float = 0.5
    rigid_mu: float = 0.5
    torsional_m: float = 0.003
    condim_pad_object: int = 4
    condim_rigid: int = 3
    impratio: float = 1000.0
    cone: str = "elliptic"
    integrator: str = "implicitfast"
    solver: str = "Newton"
    iterations: int = 100
    tolerance: float = 1e-6
    dt: float = 1 / 240
    multiccd: bool = False
    margin: float = 0.0
    gap: float = 0.0


TRAINING = ContactModel()
"""The training hand's contact model, with MuJoCo's standard margin and gap (0). In plain MJCF the training
environment's gap of 10 mm with margin 0 would activate contacts only beyond 10 mm of penetration; Newton handles its
gap differently, so its candidate-contact behaviour is not reproduced in native MJCF."""
