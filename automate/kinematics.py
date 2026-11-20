"""Name the joint left by a set of surface contacts.

A contact at point p with normal n forbids any small motion that moves p along
n. For a twist (w, v) (turn rate w, slide rate v) the velocity of p is
v + w x p, so each contact gives one linear equation

    (p x n) . w + n . v = 0.

Stacking the equations for every contact point and taking the null space gives
the motions that survive; their number is the degrees of freedom and their
shape names the lower pair (Reuleaux): rigid, prismatic, revolute, helical,
cylindrical, planar, spherical.
"""

from __future__ import annotations

import numpy as np


def classify_joint(points: np.ndarray, normals: np.ndarray, rel_tol: float = 2e-3) -> tuple[str, int]:
    if len(points) < 1:
        return "unknown", -1
    o = points.mean(axis=0)
    p = points - o
    L = max(float(np.sqrt((p**2).sum(axis=1).mean())), 1e-9)
    p = p / L
    n = normals / np.linalg.norm(normals, axis=1, keepdims=True)
    rows = np.hstack([np.cross(p, n), n])
    # null space of the N x 6 constraint matrix, from the 6 x 6 normal matrix
    # (singular values of `rows` are the square roots of its eigenvalues)
    M = rows.T @ rows
    _, ev, Vt = np.linalg.svd(M)
    s_full = np.sqrt(np.clip(ev, 0, None))
    rank = int(np.sum(s_full > rel_tol * max(s_full[0], 1e-12)))
    basis = Vt[rank:]  # each row: (w, v) in scaled coordinates
    dof = 6 - rank
    return _name(basis, dof), dof


def _name(basis: np.ndarray, dof: int) -> str:
    if dof == 0:
        return "rigid"
    W = basis[:, :3]
    V = basis[:, 3:]
    w_rank = _rank(W)
    v_rank_pure = _rank(V) if w_rank == 0 else None
    if dof == 1:
        w, v = W[0], V[0]
        nw = np.linalg.norm(w)
        if nw < 1e-6:
            return "prismatic"
        pitch = float(np.dot(w, v)) / (nw * nw)
        return "revolute" if abs(pitch) < 1e-3 else "helical"
    if dof == 2:
        if w_rank == 1:
            # a rotation axis and a translation along it
            w = W[np.argmax(np.linalg.norm(W, axis=1))]
            w = w / np.linalg.norm(w)
            # the translation part: combination with zero rotation
            trans = _pure_translations(basis)
            if len(trans) == 1 and abs(abs(float(np.dot(trans[0], w))) - 1) < 1e-3:
                return "cylindrical"
        if w_rank == 0 and v_rank_pure == 2:
            return "planar slide (2 translations)"
        return "2-DOF"
    if dof == 3:
        trans = _pure_translations(basis)
        if w_rank == 3 and len(trans) == 0:
            return "spherical"
        if w_rank == 1 and len(trans) == 2:
            return "planar"
        return "3-DOF"
    return f"{dof}-DOF"


def _rank(M: np.ndarray, tol: float = 1e-6) -> int:
    if M.size == 0:
        return 0
    s = np.linalg.svd(M, compute_uv=False)
    return int(np.sum(s > tol))


def _pure_translations(basis: np.ndarray) -> list[np.ndarray]:
    """Directions of the surviving motions with no rotation."""
    W = basis[:, :3]
    # combinations c with W^T c = 0
    _, s, Vt = np.linalg.svd(W.T)
    rank = int(np.sum(s > 1e-6))
    combos = Vt[rank:]
    out = []
    for c in combos:
        v = c @ basis[:, 3:]
        nv = np.linalg.norm(v)
        if nv > 1e-6:
            out.append(v / nv)
    return out
