"""Small rigid-body helpers: transforms, Kabsch rotation, null spaces."""

from __future__ import annotations

import math

import numpy as np
from OCP.gp import gp_Trsf
from OCP.TopLoc import TopLoc_Location


def trsf_to_matrix(trsf: gp_Trsf) -> np.ndarray:
    m = np.eye(4)
    for r in range(3):
        for c in range(4):
            m[r, c] = trsf.Value(r + 1, c + 1)
    return m


def location_to_matrix(loc: TopLoc_Location) -> np.ndarray:
    return trsf_to_matrix(loc.Transformation())


def matrix_to_trsf(m: np.ndarray) -> gp_Trsf:
    t = gp_Trsf()
    t.SetValues(
        m[0, 0], m[0, 1], m[0, 2], m[0, 3],
        m[1, 0], m[1, 1], m[1, 2], m[1, 3],
        m[2, 0], m[2, 1], m[2, 2], m[2, 3],
    )
    return t


def make_T(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def apply(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    pts = np.atleast_2d(pts)
    return pts @ T[:3, :3].T + T[:3, 3]


def rotate(T: np.ndarray, dirs: np.ndarray) -> np.ndarray:
    return np.atleast_2d(dirs) @ T[:3, :3].T


def invert(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ T[:3, 3]
    return Ti


def kabsch(src: np.ndarray, dst: np.ndarray, w: np.ndarray | None = None) -> np.ndarray:
    """Rotation R minimising sum w |R src_i - dst_i|^2 over direction pairs."""
    if w is None:
        w = np.ones(len(src))
    H = (src * w[:, None]).T @ dst
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T)) or 1.0
    D = np.diag([1.0, 1.0, d])
    return Vt.T @ D @ U.T


def rotation_between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Smallest rotation taking unit vector a onto unit vector b."""
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    if np.linalg.norm(v) < 1e-12:
        if c > 0:
            return np.eye(3)
        # 180 degrees about any axis perpendicular to a
        p = np.array([1.0, 0, 0]) if abs(a[0]) < 0.9 else np.array([0, 1.0, 0])
        k = np.cross(a, p)
        k /= np.linalg.norm(k)
        return axis_angle(k, math.pi)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * (1.0 / (1.0 + c))


def axis_angle(k: np.ndarray, angle: float) -> np.ndarray:
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


def null_space(A: np.ndarray, rel_tol: float = 1e-9) -> np.ndarray:
    """Orthonormal basis (columns) of the null space of A."""
    n = A.shape[1]
    if A.size == 0:
        return np.eye(n)
    _, s, Vt = np.linalg.svd(A)
    smax = s[0] if len(s) else 0.0
    rank = int(np.sum(s > rel_tol * max(smax, 1e-300))) if smax > 0 else 0
    return Vt[rank:].T


def rank_of(vectors: np.ndarray, tol: float = 1e-6) -> int:
    if len(vectors) == 0:
        return 0
    s = np.linalg.svd(np.atleast_2d(vectors), compute_uv=False)
    return int(np.sum(s > tol * max(s[0], 1e-300)))


def rotation_angle(R: np.ndarray) -> float:
    return math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))
