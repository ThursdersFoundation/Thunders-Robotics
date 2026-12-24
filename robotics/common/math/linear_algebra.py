"""Small linear-algebra helpers shared across the robotics library.

Everything works on plain numpy arrays; numpy is the only dependency.
Conventions: rotation matrices are 3x3 SO(3) matrices, poses are 4x4
homogeneous transforms, vectors are 1-D numpy arrays.
"""
from __future__ import annotations

import numpy as np


def skew(v):
    """Skew-symmetric matrix ``[v]_x`` such that ``[v]_x @ w == cross(v, w)``."""
    v = np.asarray(v, dtype=float).ravel()
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ])


def skew_inverse(S):
    """Recover the 3-vector from a skew-symmetric matrix (``[v]_x -> v``)."""
    S = np.asarray(S, dtype=float)
    return 0.5 * np.array([
        S[2, 1] - S[1, 2],
        S[0, 2] - S[2, 0],
        S[1, 0] - S[0, 1],
    ])


def rotation_x(angle):
    """Elementary rotation about the x axis."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rotation_y(angle):
    """Elementary rotation about the y axis."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rotation_z(angle):
    """Elementary rotation about the z axis."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def is_rotation_matrix(R, tol=1e-5):
    """Return True when R is a proper rotation matrix (R R^T = I, det = +1)."""
    R = np.asarray(R, dtype=float)
    if R.shape != (3, 3):
        return False
    if not np.allclose(R @ R.T, np.eye(3), atol=tol):
        return False
    return bool(np.isclose(np.linalg.det(R), 1.0, atol=1e-4))


def project_to_so3(M):
    """Nearest proper rotation matrix to M in the Frobenius norm (SVD)."""
    U, _, Vt = np.linalg.svd(np.asarray(M, dtype=float))
    D = np.eye(3)
    if np.linalg.det(U @ Vt) < 0:
        D[2, 2] = -1.0
    return U @ D @ Vt


def homogeneous(R, p):
    """Build a 4x4 homogeneous transform from a rotation and a translation."""
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, dtype=float)
    T[:3, 3] = np.asarray(p, dtype=float).ravel()
    return T


def solve_symmetric(A, b):
    """Solve a symmetric positive-definite system with a Cholesky fallback."""
    A = np.asarray(A, dtype=float)
    b = np.asarray(b, dtype=float)
    try:
        return np.linalg.solve(A, b)
    except np.linalg.LinAlgError:
        return np.linalg.lstsq(A, b, rcond=None)[0]
