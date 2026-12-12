"""Study 2A/2B analytical contact representation: closed forms, equilibrium, unilateral behaviour, convergence and
frame invariance (``core.contact_mechanics``)."""

import numpy as np
import pytest

from core.contact_mechanics import discrete as dc
from core.contact_mechanics.foundation import Block, Cylinder, Foundation, Sphere
from core.contact_surface import PadGeometry

MM = 1e-3
KA = 1e9
FLAT = PadGeometry("flat")


@pytest.fixture(scope="module")
def flat():
    return Foundation(FLAT, k_a=KA, n=800)


def test_dimensions_and_zero_load(flat):
    blk = Block(8 * MM, 8 * MM)
    F, M, area, _ = flat.wrench(blk, (0.0, 0.0, 0.0))
    assert np.allclose(F, 0) and np.allclose(M, 0) and area == 0.0  # touching, no compression
    F, M, area, _ = flat.wrench(blk, (-1e-4, 0.0, 0.0))
    assert F[2] == 0.0  # unilateral: separated gives no tension


def test_flat_block_full_contact_matches_closed_form(flat):
    blk = Block(8 * MM, 8 * MM); A = (16 * MM) ** 2
    d = 50e-6
    K = flat.stiffness(blk, (d, 0.0, 0.0))
    assert K[0, 0] == pytest.approx(KA * A, rel=2e-3)
    assert K[1, 1] == pytest.approx(KA * (16 * MM) * (16 * MM) ** 3 / 12, rel=5e-3)  # k_a W L^3 / 12 about x
    assert K[2, 2] == pytest.approx(K[1, 1], rel=5e-3)
    assert abs(K[0, 1]) < 1e-6 * K[0, 0] * MM and abs(K[1, 2]) < 1e-6 * K[1, 1]  # symmetric: no coupling


def test_sphere_and_cylinder_force_equal_k_a_times_overlap_volume(flat):
    R, d = 10 * MM, 0.3 * MM
    F = flat.wrench(Sphere(R), (d, 0, 0))[0][2]
    assert F == pytest.approx(KA * np.pi * d**2 * (R - d / 3), rel=5e-3)  # spherical cap volume
    Rc, hl = 5 * MM, 8 * MM
    F = flat.wrench(Cylinder(Rc, hl, "y"), (d, 0, 0))[0][2]
    seg = Rc**2 * np.arccos((Rc - d) / Rc) - (Rc - d) * np.sqrt(2 * Rc * d - d * d)
    assert F == pytest.approx(KA * 2 * hl * seg, rel=1e-2)


def test_partial_contact_tilted_block_closed_form(flat):
    """Tilt beyond lift-off: a triangular pressure wedge of length c with F = k_a W theta c^2 / 2 and the load at c/3
    from the low edge."""
    blk = Block(8 * MM, 8 * MM); W = 16 * MM; F = 2.0; th = np.radians(0.25)
    d = flat.equilibrium(blk, F, alpha=(th, 0.0))
    _, _, _, cop = flat.wrench(blk, (d, th, 0.0))
    c = np.sqrt(2 * F / (KA * W * th))
    assert c < 16 * MM
    assert cop[1] == pytest.approx(-(8 * MM - c / 3), abs=0.03 * MM)


def test_equilibrium_balances_the_preload(flat):
    for ind in (Block(8 * MM, 8 * MM), Sphere(10 * MM), Cylinder(5 * MM, 8 * MM)):
        for F in (0.5, 2.0, 5.0):
            d = flat.equilibrium(ind, F, alpha=(np.radians(0.5), 0.0))
            assert flat.wrench(ind, (d, np.radians(0.5), 0.0))[0][2] == pytest.approx(F, rel=1e-6)


def test_grid_convergence():
    blk = Block(8 * MM, 8 * MM); th = np.radians(0.25)
    cops = []
    for n in (200, 400, 800):
        f = Foundation(FLAT, k_a=KA, n=n); d = f.equilibrium(blk, 2.0, alpha=(th, 0)); cops.append(f.wrench(blk, (d, th, 0))[3][1])
    assert abs(cops[2] - cops[1]) < abs(cops[1] - cops[0]) + 1e-9 and abs(cops[2] - cops[1]) < 0.02 * MM


def test_wrench_reference_point_invariance(flat):
    """M_o' = M_o + (o - o') x F for the same pressure field."""
    blk = Block(8 * MM, 8 * MM); u = (40e-6, np.radians(0.05), np.radians(-0.03))
    F, M0, _, _ = flat.wrench(blk, u, o=(0.0, 0.0))
    # the same field seen from a shifted reference: shift the block and o together, then compare moments
    F1, M1, _, _ = flat.wrench(blk, u, o=(0.0, 0.0))
    shift = np.array([2 * MM, -1 * MM, 0.0])
    M_shift = M0 + np.cross(-shift, F)
    p = flat.pressure(blk, u); r = np.stack([flat.X - shift[0], flat.Y - shift[1], flat.H], -1)
    M_direct = np.cross(r.reshape(-1, 3), (p * flat.dA).reshape(-1, 1) * np.array([0, 0, 1.0])).sum(0)
    assert np.allclose(M_direct, M_shift, rtol=1e-9, atol=1e-12)


# ---- discrete springs -------------------------------------------------------------------------------------------
def test_discrete_stiffness_is_spatial_covariance_and_schur():
    rng = np.random.default_rng(0)
    xy = rng.uniform(-8e-3, 8e-3, (7, 2)); k = rng.uniform(1e4, 5e4, 7)
    K = dc.stiffness(xy, k, o=(1e-3, -2e-3))
    Kr = dc.schur_rotational(K)
    K0, c, C = dc.spatial_moments(xy, k)
    # rotated coordinates r = (-y, x): K_rot = R C R^T
    Rm = np.array([[0, -1], [1, 0]])
    assert np.allclose(Kr, Rm @ C @ Rm.T, rtol=1e-10)
    assert K[0, 0] == pytest.approx(K0)
    # independent of the reference point
    assert np.allclose(dc.schur_rotational(dc.stiffness(xy, k, o=(5e-3, 3e-3))), Kr, rtol=1e-10)


def test_discrete_stiffness_by_finite_differences():
    xy = np.array([[-6e-3, -5e-3], [6e-3, -4e-3], [1e-3, 7e-3]]); k = np.array([2e4, 3e4, 1e4])
    u = np.array([1e-4, 1e-3, -2e-3])  # all active
    K = dc.stiffness(xy, k)
    Kfd = np.zeros((3, 3)); h = (1e-7, 1e-6, 1e-6)
    sgn = np.array([1.0, -1.0, -1.0])
    for j in range(3):
        e = np.zeros(3); e[j] = h[j]
        Kfd[:, j] = sgn * (dc.respond(xy, k, u + e)[2] - dc.respond(xy, k, u - e)[2]) / (2 * h[j])
    assert np.allclose(K, Kfd, rtol=1e-6)


def test_two_points_at_gauss_nodes_match_a_uniform_strip():
    """Two equal springs at +-L/(2 sqrt 3) reproduce a uniform strip's normal and rotational stiffness."""
    L, kA_line = 16e-3, 1e6  # stiffness per unit length
    a = dc.two_point_matching(L)
    xy = np.array([[-a, 0.0], [a, 0.0]]); k = np.full(2, kA_line * L / 2)
    Kr = dc.schur_rotational(dc.stiffness(xy, k))
    assert Kr[1, 1] == pytest.approx(kA_line * L**3 / 12, rel=1e-12)  # about y (x positions)
    one = dc.schur_rotational(dc.stiffness(np.array([[0.0, 0.0]]), [kA_line * L]))
    assert one[1, 1] == 0.0  # a single central point has no rotational stiffness


def test_discrete_preload_equilibrium_and_activation():
    xy = np.array([[-8e-3, 0], [-3e-3, 0], [3e-3, 0], [8e-3, 0]]); k = np.full(4, 1e5)
    for alpha in ((0, 0), (0, np.radians(1)), (0, np.radians(-3))):
        d = dc.preload_equilibrium(xy, k, 2.0, alpha)
        f, act, G = dc.respond(xy, k, (d, *alpha))
        assert G[0] == pytest.approx(2.0, rel=1e-12) and (f >= 0).all()
    f, act, _ = dc.respond(xy, k, (dc.preload_equilibrium(xy, k, 2.0, (0, np.radians(3))), 0, np.radians(3)))
    assert act.sum() < 4  # large tilt: some contacts lift off


# ---- wrench capability (2C) -------------------------------------------------------------------------------------
from core.contact_mechanics import capability as cap  # noqa: E402

Z = np.array([0.0, 0.0, 1.0])


def test_single_contact_tangential_capacity_is_mu_fn():
    p = np.zeros((1, 3)); n = Z[None]
    for m in (4, 8, 16):
        Ft = cap.max_wrench(p, n, [1, 0, 0, 0, 0, 0], 2.0, mu=0.8, m=m)
        assert Ft == pytest.approx(0.8 * 2.0, rel=1e-9)  # a generator points along x: exact
        Fd = cap.max_wrench(p, n, [np.cos(np.pi / m), np.sin(np.pi / m), 0, 0, 0, 0], 2.0, mu=0.8, m=m)
        assert Fd == pytest.approx(0.8 * 2.0 * np.cos(np.pi / m), rel=1e-6)  # between generators: inscribed


def test_single_point_has_no_bending_or_torsion_without_explicit_torsion():
    c = cap.capacities(np.zeros((1, 3)), Z[None], 2.0, mu=1.0)
    assert c["M_x"] == pytest.approx(0, abs=1e-12) and c["M_z"] == pytest.approx(0, abs=1e-12)
    c = cap.capacities(np.zeros((1, 3)), Z[None], 2.0, mu=1.0, mu_t=0.003)
    assert c["M_z"] == pytest.approx(0.003 * 2.0, rel=1e-6)  # explicit torsional friction only


def test_ring_torsion_and_bending_limits():
    r, N, Fn, mu = 5e-3, 12, 3.0, 0.7
    ph = 2 * np.pi * np.arange(N) / N
    P = np.column_stack([r * np.cos(ph), r * np.sin(ph), np.zeros(N)]); Nn = np.tile(Z, (N, 1))
    c = cap.capacities(P, Nn, Fn, mu=mu, m=16)
    # mu sum r_i f_i = mu Fn r: the LP loads the ring points whose tangent coincides with a pyramid generator (exact)
    assert c["M_z"] == pytest.approx(mu * Fn * r, rel=1e-9)
    assert c["M_x"] == pytest.approx(Fn * r, rel=1e-9)  # all load on the outermost point in y


def test_disk_torsion_approaches_two_thirds_mu_fn_R():
    R, Fn, mu = 6e-3, 2.0, 1.0
    g = np.linspace(-R, R, 41); X, Y = np.meshgrid(g, g); m_ = X**2 + Y**2 <= R**2
    P = np.column_stack([X[m_], Y[m_], np.zeros(m_.sum())])
    # uniform pressure: fix every contact's normal force at Fn/N by bounding; here we check the pure-torsion bound
    # mu sum r_i f_i with the LP free to redistribute normal force, which exceeds 2/3 mu Fn R (it loads the rim)
    Mz = cap.max_wrench(P, np.tile(Z, (len(P), 1)), [0, 0, 0, 0, 0, 1], Fn, mu=mu, m=32, fixed={0: 0, 1: 0, 3: 0, 4: 0})
    assert Mz <= mu * Fn * R + 1e-9 and Mz > (2 / 3) * mu * Fn * R


def test_wedge_between_steep_flanks_self_locks():
    """Two flanks at +-60 deg from vertical with mu 1.3 (friction angle 52 deg): a rigid wedge carries unbounded lateral
    load at finite preload; with mu 0.3 it is bounded."""
    t = np.radians(60)
    P = np.array([[-1e-3, 0, 0], [1e-3, 0, 0]]); N = np.array([[np.sin(t), 0, np.cos(t)], [-np.sin(t), 0, np.cos(t)]])
    assert cap.max_wrench(P, N, [1, 0, 0, 0, 0, 0], 1.0, mu=1.3, m=16) == np.inf
    assert np.isfinite(cap.max_wrench(P, N, [1, 0, 0, 0, 0, 0], 1.0, mu=0.3, m=16))


# ---- common wrench measurands ----------------------------------------------------------------------------------
from core.contact_mechanics import wrench as wr  # noqa: E402


def test_vertical_cop_and_line_of_action_agree_for_vertical_forces():
    rng = np.random.default_rng(1)
    P = np.column_stack([rng.uniform(-8e-3, 8e-3, (6, 2)), np.zeros(6)]); f = np.column_stack([np.zeros((6, 2)), rng.uniform(0.1, 1, 6)])
    F, M = wr.total_wrench(P, f, o=(1e-3, -2e-3, 0))
    assert np.allclose(wr.cop_vertical(P, f), wr.line_of_action(F, M, o=(1e-3, -2e-3, 0)), atol=1e-12)


def test_line_of_action_differs_with_inclined_forces_and_is_reference_invariant():
    P = np.array([[-4e-3, 0, -0.5e-3], [4e-3, 0, -0.5e-3]]); f = np.array([[0.3, 0, 1.0], [0.3, 0, 1.0]])
    F, M0 = wr.total_wrench(P, f, o=(0, 0, 0)); F2, M2 = wr.total_wrench(P, f, o=(2e-3, 1e-3, 3e-3))
    a = wr.line_of_action(F, M0, (0, 0, 0)); b = wr.line_of_action(F2, M2, (2e-3, 1e-3, 3e-3))
    assert np.allclose(a, b, atol=1e-12)
    assert not np.allclose(a, wr.cop_vertical(P, f))  # inclined forces: line of action at z=0 shifts from the CoP


def test_moment_reference_transfer():
    P = np.array([[1e-3, 2e-3, 0], [-3e-3, 1e-3, 0]]); f = np.array([[0.1, 0, 1], [0, -0.2, 2]]); tau = np.array([[0, 0, 1e-4], [0, 0, -2e-4]])
    F, Ma = wr.total_wrench(P, f, tau, o=(0, 0, 0)); _, Mb = wr.total_wrench(P, f, tau, o=(1e-3, -1e-3, 2e-3))
    assert np.allclose(Mb, Ma - np.cross(np.array([1e-3, -1e-3, 2e-3]), F))
