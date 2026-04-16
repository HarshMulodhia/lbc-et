"""Low-level SO(3) and linear-algebra helpers.

All symbols match docs/01_math_foundations.md.
"""
from __future__ import annotations
import numpy as np
from numpy.typing import NDArray


def skew(v: NDArray) -> NDArray:
    """3×3 skew-symmetric matrix [v]_× (so(3) embedding)."""
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ])


def vee(S: NDArray) -> NDArray:
    """Inverse of skew: extract axial vector from skew-symmetric matrix."""
    return np.array([S[2, 1], S[0, 2], S[1, 0]])


def unit(v: NDArray, eps: float = 1e-9) -> tuple[NDArray, float]:
    """Return (v/‖v‖, ‖v‖); returns (e_z, eps) for near-zero input."""
    n = np.linalg.norm(v)
    if n < eps:
        return np.array([0.0, 0.0, 1.0]), eps
    return v / n, n


def orthonormalize(R: NDArray) -> NDArray:
    """Project R onto SO(3) via SVD: R ← U Vᵀ with det=+1."""
    U, _, Vt = np.linalg.svd(R)
    Rn = U @ Vt
    if np.linalg.det(Rn) < 0:
        U[:, -1] *= -1.0
        Rn = U @ Vt
    return Rn
