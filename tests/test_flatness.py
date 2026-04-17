"""Unit tests for src/flatness.py.

Tests flatness-map invariants:
  - R_d ∈ SO(3)
  - T_ff > 0 at hover
  - Derivatives consistent with zero-jerk at hover
"""
import numpy as np
import pytest
from src.flatness import (
    flat_reference, flatness_map, hover_reference,
    step_reference, figure8_reference,
)
from src.utils.math_utils import orthonormalize


def test_flat_reference_shapes():
    ref = flat_reference(0.0)
    assert ref.p_d.shape == (3,)
    assert ref.a_d.shape == (3,)
    assert ref.j_d.shape == (3,)
    assert ref.s_d.shape == (3,)


def test_flatness_map_R_d_in_SO3():
    """R_d must satisfy R R^T = I and det(R) = +1."""
    ref = flat_reference(1.5)
    ref_n1 = flat_reference(1.51)
    ref_n2 = flat_reference(1.52)
    ff = flatness_map(ref, mass=1.5, ref_next=ref_n1, ref_next2=ref_n2, dt=0.01)
    R_d = ff.R_d
    np.testing.assert_allclose(R_d @ R_d.T, np.eye(3), atol=1e-9)
    assert abs(np.linalg.det(R_d) - 1.0) < 1e-9


def test_flatness_map_T_ff_positive():
    ref = hover_reference(0.0)
    ff = flatness_map(ref, mass=1.5)
    assert ff.T_ff > 0.0


def test_flatness_map_hover_thrust():
    """At hover T_ff should equal m*g."""
    mass = 1.5
    ref = hover_reference(0.0)
    ff = flatness_map(ref, mass=mass)
    np.testing.assert_allclose(ff.T_ff, mass * 9.81, rtol=1e-6)


def test_hover_reference_zero_derivatives():
    ref = hover_reference(5.0)
    np.testing.assert_allclose(ref.v_d, np.zeros(3), atol=1e-12)
    np.testing.assert_allclose(ref.a_d, np.zeros(3), atol=1e-12)
    assert ref.dpsi_d == 0.0


def test_flatness_map_Omega_d_shape():
    ref = flat_reference(2.0)
    ref_n1 = flat_reference(2.01)
    ref_n2 = flat_reference(2.02)
    ff = flatness_map(ref, mass=1.5, ref_next=ref_n1, ref_next2=ref_n2, dt=0.01)
    assert ff.Omega_d.shape == (3,)
    assert ff.dOmega_d.shape == (3,)


def test_flatness_map_no_next_zeros():
    """When ref_next is not provided, Omega_d and dOmega_d must be zero."""
    ref = flat_reference(0.0)
    ff = flatness_map(ref, mass=1.5)
    np.testing.assert_allclose(ff.Omega_d, np.zeros(3), atol=1e-12)
    np.testing.assert_allclose(ff.dOmega_d, np.zeros(3), atol=1e-12)


def test_figure8_reference_altitude_constant():
    for t in np.linspace(0, 20, 50):
        ref = figure8_reference(t, altitude=2.0)
        assert abs(ref.p_d[2] - 2.0) < 1e-9


def test_step_reference_switches():
    ref_before = step_reference(1.9, t_step=2.0)
    ref_after = step_reference(2.0, t_step=2.0)
    assert ref_before.p_d[0] == pytest.approx(0.0)
    assert ref_after.p_d[0] == pytest.approx(2.0)
