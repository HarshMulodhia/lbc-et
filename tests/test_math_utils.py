"""Unit tests for src/utils/math_utils.py.

Tests SO(3) invariants: skew/vee roundtrip, orthonormalize, unit vector.
"""
import numpy as np
import pytest
from src.utils.math_utils import skew, vee, unit, orthonormalize


def test_skew_antisymmetric():
    v = np.array([1.0, 2.0, 3.0])
    S = skew(v)
    np.testing.assert_allclose(S + S.T, np.zeros((3, 3)), atol=1e-12)


def test_skew_vee_roundtrip():
    v = np.array([4.2, -1.7, 0.9])
    np.testing.assert_allclose(vee(skew(v)), v, atol=1e-12)


def test_vee_skew_roundtrip():
    v = np.array([0.5, -2.1, 3.3])
    S = skew(v)
    np.testing.assert_allclose(skew(vee(S)), S, atol=1e-12)


def test_unit_normalizes():
    v = np.array([3.0, 4.0, 0.0])
    u, n = unit(v)
    assert abs(n - 5.0) < 1e-9
    np.testing.assert_allclose(np.linalg.norm(u), 1.0, atol=1e-9)


def test_unit_near_zero_returns_ez():
    u, n = unit(np.zeros(3))
    np.testing.assert_allclose(u, [0.0, 0.0, 1.0], atol=1e-9)


def test_orthonormalize_det_plus_one():
    rng = np.random.default_rng(42)
    R = np.eye(3) + 0.1 * rng.standard_normal((3, 3))
    Rn = orthonormalize(R)
    assert abs(np.linalg.det(Rn) - 1.0) < 1e-9


def test_orthonormalize_is_rotation():
    R = np.array([[1.1, 0.0, 0.2], [0.0, 0.9, 0.1], [-0.1, 0.0, 1.0]])
    Rn = orthonormalize(R)
    np.testing.assert_allclose(Rn @ Rn.T, np.eye(3), atol=1e-9)


def test_skew_cross_product_identity():
    """[v]_× w == v × w for all v, w."""
    v = np.array([1.0, 0.0, 0.0])
    w = np.array([0.0, 1.0, 0.0])
    np.testing.assert_allclose(skew(v) @ w, np.cross(v, w), atol=1e-12)
