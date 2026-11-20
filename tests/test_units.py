"""Unit checks: face description and joint naming."""

from __future__ import annotations

import numpy as np
from build123d import Box, Cone, Cylinder, Sphere, Torus

from automate.kinematics import classify_joint
from automate.step_io import faces_of
from automate.surfaces import describe_faces


def _kinds(shape):
    return sorted(d.kind for d in describe_faces(faces_of(shape.wrapped)))


def test_face_kinds_and_convexity():
    assert _kinds(Box(10, 10, 10)) == ["plane"] * 6
    descs = describe_faces(faces_of((Box(20, 20, 20) - Cylinder(4, 20)).wrapped))
    hole = [d for d in descs if d.kind == "cylinder"]
    assert hole and all(d.convex == -1 and abs(d.radius - 4) < 1e-9 for d in hole)
    shaft = [d for d in describe_faces(faces_of(Cylinder(4, 20).wrapped)) if d.kind == "cylinder"]
    assert shaft and all(d.convex == 1 for d in shaft)
    assert "sphere" in _kinds(Sphere(5))
    assert "torus" in _kinds(Torus(10, 2))
    cone = [d for d in describe_faces(faces_of(Cone(10, 5, 10).wrapped)) if d.kind == "cone"]
    assert cone and cone[0].convex == 1


def test_plane_normals_point_out_of_material():
    descs = describe_faces(faces_of(Box(10, 10, 10).wrapped))
    for d in descs:
        # outward normal points away from the box centre
        assert np.dot(d.direction, d.point) > 0


def _plane_contacts(normal, centre, n=5, size=10.0):
    normal = np.asarray(normal, float)
    a = np.cross(normal, [1, 0, 0] if abs(normal[0]) < 0.9 else [0, 1, 0])
    a /= np.linalg.norm(a)
    b = np.cross(normal, a)
    g = np.linspace(-size / 2, size / 2, n)
    pts = np.array([np.asarray(centre) + u * a + v * b for u in g for v in g])
    return pts, np.tile(normal, (len(pts), 1))


def test_joint_names():
    # square key in a square socket: four walls -> slides along the axis only
    P, N = [], []
    for nrm, c in (((1, 0, 0), (4, 0, 0)), ((-1, 0, 0), (-4, 0, 0)), ((0, 1, 0), (0, 4, 0)), ((0, -1, 0), (0, -4, 0))):
        p, n = _plane_contacts(nrm, c)
        P.append(p[np.abs(p[:, 2]) <= 5])
        N.append(n[: len(P[-1])])
    assert classify_joint(np.vstack(P), np.vstack(N)) == ("prismatic", 1)
    # one plane on a plane: planar
    p, n = _plane_contacts((0, 0, 1), (0, 0, 0))
    assert classify_joint(p, n) == ("planar", 3)
    # sphere in a sphere: spherical
    rng = np.random.default_rng(0)
    v = rng.normal(size=(200, 3))
    v /= np.linalg.norm(v, axis=1, keepdims=True)
    assert classify_joint(10 * v, v) == ("spherical", 3)
    # round shaft in a round bore: cylindrical
    th = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    z = np.linspace(-10, 10, 5)
    pts = np.array([[5 * np.cos(t), 5 * np.sin(t), zz] for t in th for zz in z])
    nrm = np.array([[np.cos(t), np.sin(t), 0] for t in th for zz in z])
    assert classify_joint(pts, nrm) == ("cylindrical", 2)
