"""Coriolis/centrifugal matrix C(q, qd) via Christoffel symbols.

    C_{jk} = sum_i c_ijk qd_i,      c_ijk = 1/2 (dM_ij/dq_k + dM_ik/dq_j - dM_jk/dq_i)

satisfying the passivity property ``x^T (dM/dt - 2C) x = 0`` (skew symmetry),
which the unit tests verify numerically.
"""
from __future__ import annotations

import numpy as np


def mass_matrix_derivatives(chain, q, eps=1e-5):
    """Partial derivatives dM/dq_k, list of n matrices (central differences)."""
    q = np.asarray(q, dtype=float)
    derivs = []
    for k in range(chain.n):
        h = eps * max(1.0, abs(q[k]))
        qp, qm = q.copy(), q.copy()
        qp[k] += h
        qm[k] -= h
        derivs.append((chain.mass_matrix(qp) - chain.mass_matrix(qm)) / (2.0 * h))
    return derivs


def coriolis_matrix(chain, q, qd, eps=1e-5):
    """n x n Coriolis/centrifugal matrix for the given configuration/state."""
    q = np.asarray(q, dtype=float)
    qd = np.asarray(qd, dtype=float).ravel()
    dM = mass_matrix_derivatives(chain, q, eps)
    C = np.zeros((chain.n, chain.n))
    for j in range(chain.n):
        for k in range(chain.n):
            acc = 0.0
            for i in range(chain.n):
                # c_ijk = 1/2 (dM_jk/dq_i + dM_ji/dq_k - dM_ik/dq_j)
                c_ijk = 0.5 * (dM[i][j, k] + dM[k][j, i] - dM[j][i, k])
                acc += c_ijk * qd[i]
            C[j, k] = acc
    return C


def centrifugal_torque(chain, q, qd):
    """C(q, qd) qd as a torque vector."""
    return coriolis_matrix(chain, q, qd) @ np.asarray(qd, dtype=float).ravel()
