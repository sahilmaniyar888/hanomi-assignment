"""Reduce a B-rep face to the few numbers that describe its surface.

Every face becomes a :class:`FaceDesc`: one of the five analytic surface kinds
(plane, cylinder, cone, sphere, torus) plus its parameters, its material side
(outward normal / convexity), its area, its bounding box and a set of
area-weighted sample points used for contact checks.

Free-form (B-spline) faces that are really one of the five kinds are converted
with OpenCascade's ``GeomConvert_SurfToAnaSurf``. Anything else is kept as
``other`` and never matched (see README, "What breaks").
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.BRepTopAdaptor import BRepTopAdaptor_FClass2d
from OCP.GeomAbs import (
    GeomAbs_BezierSurface,
    GeomAbs_BSplineSurface,
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_Plane,
    GeomAbs_Sphere,
    GeomAbs_SurfaceOfExtrusion,
    GeomAbs_SurfaceOfRevolution,
    GeomAbs_Torus,
)
from OCP.Geom import (
    Geom_ConicalSurface,
    Geom_CylindricalSurface,
    Geom_Plane,
    Geom_SphericalSurface,
    Geom_ToroidalSurface,
)
from OCP.GeomConvert import GeomConvert_SurfToAnaSurf
from OCP.GeomLProp import GeomLProp_SLProps
from OCP.gp import gp_Pnt, gp_Pnt2d
from OCP.ShapeAnalysis import ShapeAnalysis_Surface
from OCP.TopAbs import TopAbs_IN, TopAbs_ON, TopAbs_REVERSED
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Face

from .step_io import area_of

KINDS = ("plane", "cylinder", "cone", "sphere", "torus")


def _v(p) -> np.ndarray:
    return np.array([p.X(), p.Y(), p.Z()], dtype=float)


def _unit(v: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(v)
    return v / n if n > 0 else v


@dataclass
class FaceDesc:
    """Analytic description of one face, in assembly coordinates."""

    face_id: int  # 1-based, per part
    kind: str  # plane | cylinder | cone | sphere | torus | other
    face: TopoDS_Face = field(repr=False)
    area: float = 0.0
    centroid: np.ndarray = field(default_factory=lambda: np.zeros(3), repr=False)
    bbox_min: np.ndarray = field(default_factory=lambda: np.zeros(3), repr=False)
    bbox_max: np.ndarray = field(default_factory=lambda: np.zeros(3), repr=False)
    # plane: point + outward normal
    # cylinder/cone/torus: axis point + axis direction
    # sphere/torus: centre (= point)
    point: np.ndarray = field(default_factory=lambda: np.zeros(3), repr=False)
    direction: np.ndarray = field(default_factory=lambda: np.zeros(3), repr=False)
    radius: float = 0.0  # cylinder, sphere; torus major radius
    minor_radius: float = 0.0  # torus tube radius
    half_angle: float = 0.0  # cone, radians, > 0; direction points the way the cone widens
    convex: int = 0  # +1 material inside the curved surface (shaft), -1 outside (hole)
    _samples: tuple | None = field(default=None, repr=False)
    _sas: object = field(default=None, repr=False)
    # set on placed copies: the prototype description and the placement matrix
    _proto: "FaceDesc | None" = field(default=None, repr=False)
    _T: np.ndarray | None = field(default=None, repr=False)

    def transformed(self, T: np.ndarray) -> "FaceDesc":
        """Copy placed by the rigid 4x4 matrix T; samples and contains() reuse the prototype."""
        from .geometry import apply, invert, rotate

        base = self._proto if self._proto is not None else self
        Ttot = T if self._T is None else T @ self._T
        corners = np.array(
            [[x, y, z] for x in (base.bbox_min[0], base.bbox_max[0])
             for y in (base.bbox_min[1], base.bbox_max[1])
             for z in (base.bbox_min[2], base.bbox_max[2])]
        )
        c = apply(Ttot, corners)
        out = FaceDesc(
            face_id=base.face_id, kind=base.kind, face=base.face, area=base.area,
            centroid=apply(Ttot, base.centroid)[0], bbox_min=c.min(0), bbox_max=c.max(0),
            point=apply(Ttot, base.point)[0], direction=rotate(Ttot, base.direction)[0],
            radius=base.radius, minor_radius=base.minor_radius, half_angle=base.half_angle,
            convex=base.convex,
        )
        out._proto = base
        out._T = Ttot
        out._Tinv = invert(Ttot)  # type: ignore[attr-defined]
        return out

    # ------------------------------------------------------------------ geometry
    @property
    def size(self) -> float:
        """Characteristic size, used for relative tolerances."""
        if self.kind in ("cylinder", "sphere"):
            return 2 * self.radius
        if self.kind == "torus":
            return 2 * self.minor_radius
        return float(np.linalg.norm(self.bbox_max - self.bbox_min))

    def summary(self) -> str:
        p = np.round(self.point, 3).tolist()
        d = np.round(self.direction, 4).tolist()
        if self.kind == "plane":
            return f"plane n={d} p={p}"
        if self.kind == "cylinder":
            return f"cylinder r={self.radius:.4g} axis={d} at {p} {'convex' if self.convex > 0 else 'concave'}"
        if self.kind == "cone":
            return (
                f"cone half-angle={math.degrees(self.half_angle):.3f}deg apex={p} opens={d} "
                f"{'convex' if self.convex > 0 else 'concave'}"
            )
        if self.kind == "sphere":
            return f"sphere r={self.radius:.4g} centre={p} {'convex' if self.convex > 0 else 'concave'}"
        if self.kind == "torus":
            return (
                f"torus R={self.radius:.4g} r={self.minor_radius:.4g} axis={d} centre={p} "
                f"{'convex' if self.convex > 0 else 'concave'}"
            )
        return "other (free-form, not matched)"

    def distance_to_surface(self, pts: np.ndarray) -> np.ndarray:
        """Unsigned distance from points to the (untrimmed) analytic surface."""
        x = np.atleast_2d(pts) - self.point
        if self.kind == "plane":
            return np.abs(x @ self.direction)
        if self.kind == "sphere":
            return np.abs(np.linalg.norm(x, axis=1) - self.radius)
        z = x @ self.direction
        rho = np.linalg.norm(x - np.outer(z, self.direction), axis=1)
        if self.kind == "cylinder":
            return np.abs(rho - self.radius)
        if self.kind == "cone":
            a = self.half_angle
            return np.abs(rho * math.cos(a) - z * math.sin(a))
        if self.kind == "torus":
            return np.abs(np.hypot(rho - self.radius, z) - self.minor_radius)
        return np.full(len(x), np.inf)

    def normals_at(self, pts: np.ndarray) -> np.ndarray:
        """Outward unit normals of the analytic surface at (near-surface) points."""
        x = np.atleast_2d(pts) - self.point
        if self.kind == "plane":
            return np.tile(self.direction, (len(x), 1))
        if self.kind == "sphere":
            return self.convex * x / np.linalg.norm(x, axis=1, keepdims=True)
        z = x @ self.direction
        radial = x - np.outer(z, self.direction)
        rho = np.linalg.norm(radial, axis=1, keepdims=True)
        radial = radial / np.where(rho > 1e-12, rho, 1.0)
        if self.kind == "cylinder":
            return self.convex * radial
        if self.kind == "cone":
            a = self.half_angle
            n = radial * math.cos(a) - np.outer(np.ones(len(x)), self.direction) * math.sin(a)
            return self.convex * n
        if self.kind == "torus":
            core = radial * self.radius
            v = x - core
            return self.convex * v / np.linalg.norm(v, axis=1, keepdims=True)
        raise ValueError(self.kind)

    # ------------------------------------------------------------------ sampling
    def samples(self, target: float | None = None) -> tuple[np.ndarray, np.ndarray]:
        """Area-weighted sample points on the face: (points[N,3], weights[N]).

        The face is tessellated and every triangle is split until its edges are
        shorter than ``target``; the sample is the sub-triangle centroid and the
        weight its area, so summing weights over a subset gives an area.
        """
        if self._proto is not None:
            if self._samples is None:
                from .geometry import apply

                p, w = self._proto.samples(target)
                self._samples = (apply(self._T, p) if len(p) else p, w)
            return self._samples
        if self._samples is None:
            p, w = _sample_face(self.face, self.size, target)
            if len(p) and self.kind in KINDS:
                p = self.project(p)  # mesh points sit inside curved faces; snap them onto the surface
            self._samples = (p, w)
        return self._samples

    def project(self, pts: np.ndarray) -> np.ndarray:
        """Closest points on the (untrimmed) analytic surface."""
        x = np.atleast_2d(pts) - self.point
        if self.kind == "plane":
            return pts - np.outer(x @ self.direction, self.direction)
        if self.kind == "sphere":
            n = np.linalg.norm(x, axis=1, keepdims=True)
            return self.point + self.radius * x / np.where(n > 0, n, 1)
        z = x @ self.direction
        radial = x - np.outer(z, self.direction)
        rho = np.linalg.norm(radial, axis=1, keepdims=True)
        ru = radial / np.where(rho > 1e-12, rho, 1)
        if self.kind == "cylinder":
            return self.point + np.outer(z, self.direction) + self.radius * ru
        if self.kind == "cone":
            a = self.half_angle
            u = np.outer(np.ones(len(x)), self.direction) * math.cos(a) + ru * math.sin(a)
            s_ = np.sum(x * u, axis=1, keepdims=True)
            return self.point + s_ * u
        if self.kind == "torus":
            core = self.point + self.radius * ru
            v = pts - core
            n = np.linalg.norm(v, axis=1, keepdims=True)
            return core + self.minor_radius * v / np.where(n > 0, n, 1)
        return pts

    def contains(self, pts: np.ndarray, tol: float) -> np.ndarray:
        """Which points lie on the trimmed face: near the surface and inside its boundary."""
        pts = np.atleast_2d(pts)
        if self._proto is not None:
            from .geometry import apply

            return self._proto.contains(apply(self._Tinv, pts), tol)  # type: ignore[attr-defined]
        near = self.distance_to_surface(pts) <= tol
        out = np.zeros(len(pts), dtype=bool)
        if not near.any():
            return out
        if self._sas is None:
            self._sas = (ShapeAnalysis_Surface(BRep_Tool.Surface_s(self.face)), BRepTopAdaptor_FClass2d(self.face, 1e-6))
        sas, fclass = self._sas
        for i in np.nonzero(near)[0]:
            uv = sas.ValueOfUV(gp_Pnt(*pts[i]), 1e-6)
            st = fclass.Perform(gp_Pnt2d(uv.X(), uv.Y()))
            out[i] = st in (TopAbs_IN, TopAbs_ON)
        return out


# ---------------------------------------------------------------------- build
def _bbox(face: TopoDS_Face) -> tuple[np.ndarray, np.ndarray]:
    b = Bnd_Box()
    BRepBndLib.Add_s(face, b, False)
    x0, y0, z0, x1, y1, z1 = b.Get()
    return np.array([x0, y0, z0]), np.array([x1, y1, z1])


def _outward_normal_at_mid(face: TopoDS_Face) -> tuple[np.ndarray, np.ndarray] | None:
    """A point on the face and the outward normal there (orientation applied)."""
    umin, umax, vmin, vmax = BRepTools.UVBounds_s(face)
    surf = BRep_Tool.Surface_s(face)
    classifier_pts = []
    # try the middle of the domain first, then a small grid, keep the first point inside
    for fu, fv in [(0.5, 0.5)] + [(a, b) for a in (0.25, 0.75, 0.1, 0.9) for b in (0.25, 0.75, 0.5, 0.1, 0.9)]:
        u = umin + fu * (umax - umin)
        v = vmin + fv * (vmax - vmin)
        st = BRepClass_FaceClassifier(face, gp_Pnt2d(u, v), 1e-7).State()
        classifier_pts.append((u, v))
        if st == TopAbs_IN:
            break
    u, v = classifier_pts[-1]
    props = GeomLProp_SLProps(surf, u, v, 1, 1e-9)
    if not props.IsNormalDefined():
        return None
    n = _v(props.Normal())
    if face.Orientation() == TopAbs_REVERSED:
        n = -n
    return _v(props.Value()), n


def _analytic_surface(face: TopoDS_Face):
    """The face's surface as an analytic Geom surface, converting free-form if possible."""
    adaptor = BRepAdaptor_Surface(face, True)
    t = adaptor.GetType()
    if t == GeomAbs_Plane:
        return "plane", adaptor.Plane()
    if t == GeomAbs_Cylinder:
        return "cylinder", adaptor.Cylinder()
    if t == GeomAbs_Cone:
        return "cone", adaptor.Cone()
    if t == GeomAbs_Sphere:
        return "sphere", adaptor.Sphere()
    if t == GeomAbs_Torus:
        return "torus", adaptor.Torus()
    if t in (GeomAbs_BSplineSurface, GeomAbs_BezierSurface, GeomAbs_SurfaceOfRevolution, GeomAbs_SurfaceOfExtrusion):
        surf = BRep_Tool.Surface_s(face)
        b0, b1 = _bbox(face)
        tol = max(1e-4, 1e-5 * float(np.linalg.norm(b1 - b0)))
        try:
            conv = GeomConvert_SurfToAnaSurf(surf)
            ana = conv.ConvertToAnalytical(tol)
        except Exception:  # noqa: BLE001 - OCC raises plain Standard_Failure
            ana = None
        if ana is not None:
            for cls, kind, getter in (
                (Geom_Plane, "plane", "Pln"),
                (Geom_CylindricalSurface, "cylinder", "Cylinder"),
                (Geom_ConicalSurface, "cone", "Cone"),
                (Geom_SphericalSurface, "sphere", "Sphere"),
                (Geom_ToroidalSurface, "torus", "Torus"),
            ):
                try:
                    down = cls.DownCast(ana) if hasattr(cls, "DownCast") else None
                except Exception:  # noqa: BLE001
                    down = None
                if down is None and isinstance(ana, cls):
                    down = ana
                if down is not None:
                    return kind, getattr(down, getter)()
    return "other", None


def describe_face(face: TopoDS_Face, face_id: int) -> FaceDesc:
    kind, g = _analytic_surface(face)
    b0, b1 = _bbox(face)
    d = FaceDesc(face_id=face_id, kind=kind, face=face, area=area_of(face), bbox_min=b0, bbox_max=b1)
    pn = _outward_normal_at_mid(face)
    if pn is None:
        d.kind = "other"
        return d
    p_on, n_out = pn
    d.centroid = p_on
    if kind == "other" or g is None:
        d.kind = "other"
        return d
    if kind == "plane":
        n = _v(g.Axis().Direction())
        if np.dot(n, n_out) < 0:
            n = -n
        p0 = _v(g.Location())
        # store a point on the plane close to the face, not the far-away plane origin
        d.point = p_on - np.dot(p_on - p0, n) * n
        d.direction = _unit(n)
        return d
    ax = g.Axis() if kind != "sphere" else g.Position().Axis()
    axis_dir = _unit(_v(ax.Direction()))
    if kind == "cylinder":
        d.radius = g.Radius()
        a0 = _v(ax.Location())
        # axis point: foot of the face sample on the axis (keeps it near the face)
        d.point = a0 + np.dot(p_on - a0, axis_dir) * axis_dir
        d.direction = axis_dir
    elif kind == "cone":
        semi = g.SemiAngle()
        d.half_angle = abs(semi)
        d.point = _v(g.Apex())
        d.direction = axis_dir if semi > 0 else -axis_dir
    elif kind == "sphere":
        d.radius = g.Radius()
        d.point = _v(g.Location())
        d.direction = np.zeros(3)
    elif kind == "torus":
        d.radius = g.MajorRadius()
        d.minor_radius = g.MinorRadius()
        d.point = _v(g.Location())
        d.direction = axis_dir
    # convexity: does the outward normal point away from the axis / centre?
    d.convex = 1
    geo_n = d.normals_at(p_on[None, :])[0]
    d.convex = 1 if np.dot(geo_n, n_out) > 0 else -1
    return d


def describe_faces(faces: list[TopoDS_Face]) -> list[FaceDesc]:
    return [describe_face(f, i + 1) for i, f in enumerate(faces)]


# ---------------------------------------------------------------------- sampling
def _sample_face(face: TopoDS_Face, size: float, target: float | None) -> tuple[np.ndarray, np.ndarray]:
    size = max(size, 1e-3)
    lin = max(0.005, min(0.2, size * 0.01))
    BRepMesh_IncrementalMesh(face, lin, False, 0.25, True)
    loc = TopLoc_Location()
    tri = BRep_Tool.Triangulation_s(face, loc)
    if tri is None:
        return np.zeros((0, 3)), np.zeros(0)
    trsf = loc.Transformation()
    nodes = np.array(
        [_v(tri.Node(i).Transformed(trsf)) for i in range(1, tri.NbNodes() + 1)], dtype=float
    )
    tris = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)], dtype=int) - 1
    a, b, c = nodes[tris[:, 0]], nodes[tris[:, 1]], nodes[tris[:, 2]]
    if target is None:
        total = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1).sum()
        target = max(math.sqrt(max(total, 1e-12) / 150.0), 1e-3)
    pts, wts = [], []
    for pa, pb, pc in zip(a, b, c):
        longest = max(np.linalg.norm(pb - pa), np.linalg.norm(pc - pb), np.linalg.norm(pa - pc))
        k = int(min(12, max(1, math.ceil(longest / target))))
        area = 0.5 * np.linalg.norm(np.cross(pb - pa, pc - pa))
        if area <= 0:
            continue
        sub = area / (k * k)
        e1 = (pb - pa) / k
        e2 = (pc - pa) / k
        for i in range(k):
            for j in range(k - i):
                p0 = pa + i * e1 + j * e2
                pts.append(p0 + (e1 + e2) / 3.0)
                wts.append(sub)
                if i + j < k - 1:
                    pts.append(p0 + (2 * e1 + 2 * e2) / 3.0)
                    wts.append(sub)
    if not pts:
        return np.zeros((0, 3)), np.zeros(0)
    return np.array(pts), np.array(wts)
