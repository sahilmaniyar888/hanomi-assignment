"""Find every place in an assembly where a group of selected faces fits.

Pipeline (each step is explained in README.md, "How matching works"):

1. Surface groups. Faces of one part that lie on the same analytic surface
   (a bore split in two halves by the exporter, a plane cut by a slot) are
   merged into one group. Selected faces are grouped the same way.
2. Unary filter. A selected group can only mate with a group of the same
   surface kind whose material is on the other side (convex shaft vs concave
   hole) and whose size fits (radius difference inside the fit window).
3. Interpretation tree. Selected groups are assigned to candidates one at a
   time; every new assignment must agree with the ones already made on
   placement-invariant relations (angles between directions, signed offsets
   between parallel planes, axis/point distances, a bounding-box reach test).
   Every complete assignment is kept, so all instances are found.
4. Pose. A rigid motion is solved that takes the selected faces onto their
   partners: rotation from directions (Kabsch), translation from coaxial /
   concentric equalities plus a linear program over the plane and cone gaps.
5. Verification. The faces must really overlap at one common position
   (sampled contact area), and the moved part must not pass through the
   matched part (Boolean common volume).
6. Classification. Gap extremes from the LP give the fit (EXACT / CLEARANCE /
   INTERFERENCE); the null space of the contact constraints gives the joint.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from itertools import product

import numpy as np
from scipy.optimize import linprog

from . import geometry as G
from .kinematics import classify_joint
from .step_io import Instance, face_adjacency, faces_of, shape_signature, volume_of
from .surfaces import FaceDesc, describe_faces

PLANE, CYL, CONE, SPHERE, TORUS = range(5)
KIND_CODE = {"plane": PLANE, "cylinder": CYL, "cone": CONE, "sphere": SPHERE, "torus": TORUS}
# how a direction behaves when the face is replaced by its complement (the mould)
DIR_FLIP, DIR_KEEP, DIR_UNSIGNED, DIR_NONE = range(4)
DIR_MODE = {PLANE: DIR_FLIP, CONE: DIR_KEEP, CYL: DIR_UNSIGNED, TORUS: DIR_UNSIGNED, SPHERE: DIR_NONE}


@dataclass
class Settings:
    clearance_abs: float = 0.5  # largest gap still called a fit, mm ...
    clearance_rel: float = 0.03  # ... or this fraction of the feature size, whichever is larger
    interference: float = 0.05  # largest overlap still called a fit, mm
    exact_tol: float = 0.01  # play below this is EXACT, mm
    angle_tol_deg: float = 0.5
    min_contact: float = 0.2  # overlap area / smaller face area, per face pair
    min_selected: float = 0.1  # overlap area / selected face area, per face pair
    check_collision: bool = True
    collision_frac: float = 0.0002  # extra allowed common volume / smaller part volume
    max_leaves: int = 20000

    def max_gap(self, size: float) -> float:
        return max(self.clearance_abs, self.clearance_rel * size)


def fit_size(d: FaceDesc) -> float:
    """Feature size the relative fit window applies to (diameter of round features).

    Planes and cones have no size of their own, so only the absolute window applies.
    """
    if d.kind in ("cylinder", "sphere"):
        return 2 * d.radius
    if d.kind == "torus":
        return 2 * d.minor_radius
    return 0.0


# --------------------------------------------------------------------------- groups
@dataclass
class SurfaceGroup:
    """Faces of one part instance lying on one analytic surface."""

    inst: int  # instance index, -1 for the selected part
    faces: list[FaceDesc]
    gid: int = -1

    @property
    def rep(self) -> FaceDesc:
        return max(self.faces, key=lambda f: f.area)

    @property
    def kind(self) -> int:
        return KIND_CODE[self.rep.kind]

    @property
    def area(self) -> float:
        return sum(f.area for f in self.faces)

    @property
    def bbox(self) -> tuple[np.ndarray, np.ndarray]:
        return (np.min([f.bbox_min for f in self.faces], axis=0), np.max([f.bbox_max for f in self.faces], axis=0))

    @property
    def face_ids(self) -> list[int]:
        return sorted(f.face_id for f in self.faces)

    def samples(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """points, weights, owning face index (into self.faces)."""
        P, W, I = [], [], []
        for k, f in enumerate(self.faces):
            p, w = f.samples()
            if len(p):
                P.append(p)
                W.append(w)
                I.append(np.full(len(p), k))
        if not P:
            return np.zeros((0, 3)), np.zeros(0), np.zeros(0, dtype=int)
        return np.vstack(P), np.concatenate(W), np.concatenate(I)

    def contains(self, pts: np.ndarray, tol: float) -> tuple[np.ndarray, np.ndarray]:
        """(inside any face, index of the face that contains it or -1)."""
        owner = np.full(len(pts), -1)
        for k, f in enumerate(self.faces):
            todo = owner < 0
            if not todo.any():
                break
            m = np.zeros(len(pts), dtype=bool)
            m[todo] = f.contains(pts[todo], tol)
            owner[m] = k
        return owner >= 0, owner


def same_surface(a: FaceDesc, b: FaceDesc, tol: float = 1e-3, atol: float = 1e-4) -> bool:
    if a.kind != b.kind or a.kind == "other" or a.convex != b.convex:
        return False
    if a.kind == "plane":
        return float(np.dot(a.direction, b.direction)) > 1 - atol and abs(np.dot(b.point - a.point, a.direction)) < tol
    if a.kind == "sphere":
        return abs(a.radius - b.radius) < tol and np.linalg.norm(a.point - b.point) < tol
    par = abs(float(np.dot(a.direction, b.direction))) > 1 - atol
    if not par:
        return False
    d = b.point - a.point
    off_axis = np.linalg.norm(d - np.dot(d, a.direction) * a.direction)
    if a.kind == "cylinder":
        return abs(a.radius - b.radius) < tol and off_axis < tol
    if a.kind == "cone":
        return (
            float(np.dot(a.direction, b.direction)) > 0
            and abs(a.half_angle - b.half_angle) < atol
            and np.linalg.norm(d) < tol * 10
        )
    if a.kind == "torus":
        return (
            abs(a.radius - b.radius) < tol
            and abs(a.minor_radius - b.minor_radius) < tol
            and np.linalg.norm(d) < tol
        )
    return False


def _bucket(d: FaceDesc) -> tuple:
    """Coarse hash so only faces that could share a surface are compared."""
    if d.kind == "plane":
        return (d.kind, round(float(np.dot(d.direction, d.point)), 1))
    if d.kind == "cone":
        return (d.kind, d.convex, round(d.half_angle, 3))
    return (d.kind, d.convex, round(d.radius, 2), round(d.minor_radius, 2))


def group_surfaces(descs: list[FaceDesc], inst: int, adjacency: list[set[int]] | None = None) -> list[SurfaceGroup]:
    """Merge faces on the same surface that touch each other (share an edge).

    A bore exported as two half-cylinders becomes one group; two separate
    keyseats whose sides happen to lie on the same planes stay two groups.
    Without adjacency (a bare selection) all same-surface faces are merged.
    """
    groups: list[SurfaceGroup] = []
    buckets: dict[tuple, list[SurfaceGroup]] = {}
    where: dict[int, SurfaceGroup] = {}
    for d in descs:
        if d.kind == "other":
            continue
        bucket = buckets.setdefault(_bucket(d), [])
        joined: SurfaceGroup | None = None
        for g in list(bucket):
            if not same_surface(g.faces[0], d):
                continue
            if adjacency is not None and not any((f.face_id - 1) in adjacency[d.face_id - 1] for f in g.faces):
                continue
            if joined is None:
                g.faces.append(d)
                joined = g
            else:  # d connects two groups: merge them
                joined.faces.extend(g.faces)
                bucket.remove(g)
                groups.remove(g)
        if joined is None:
            g = SurfaceGroup(inst=inst, faces=[d])
            bucket.append(g)
            groups.append(g)
    return groups


# --------------------------------------------------------------------------- index
class AssemblyIndex:
    """Analytic descriptions of every face of every instance, with caching per part."""

    def __init__(self, instances: list[Instance]):
        self.instances = instances
        self._proto_descs: dict[str, list[FaceDesc]] = {}
        self._descs: dict[int, list[FaceDesc]] = {}
        self._groups: dict[int, list[SurfaceGroup]] = {}
        self._sig: dict[str, str] = {}
        self._adj: dict[str, list[set[int]]] = {}
        self._vol: dict[int, float] = {}

    def descs(self, i: int) -> list[FaceDesc]:
        if i not in self._descs:
            inst = self.instances[i]
            if inst.part_id not in self._proto_descs:
                self._proto_descs[inst.part_id] = describe_faces(faces_of(inst.prototype))
            T = G.location_to_matrix(inst.location)
            self._descs[i] = [d.transformed(T) for d in self._proto_descs[inst.part_id]]
        return self._descs[i]

    def groups(self, i: int) -> list[SurfaceGroup]:
        if i not in self._groups:
            pid = self.instances[i].part_id
            if pid not in self._adj:
                self._adj[pid] = face_adjacency(self.instances[i].prototype)
            self._groups[i] = group_surfaces(self.descs(i), i, self._adj[pid])
        return self._groups[i]

    def signature(self, i: int) -> str:
        pid = self.instances[i].part_id
        if pid not in self._sig:
            self._sig[pid] = shape_signature(self.instances[i].prototype)
        return self._sig[pid]

    def volume(self, i: int) -> float:
        if i not in self._vol:
            self._vol[i] = volume_of(self.instances[i].prototype)
        return self._vol[i]


# --------------------------------------------------------------------------- entities
@dataclass
class Ent:
    """Vectorisable view of surface groups: one row per group."""

    kind: np.ndarray
    dir: np.ndarray
    pt: np.ndarray
    radius: np.ndarray
    minor: np.ndarray
    half_angle: np.ndarray
    convex: np.ndarray
    slack: np.ndarray  # allowed gap + overlap for this group, mm
    bmin: np.ndarray
    bmax: np.ndarray

    @staticmethod
    def of(groups: list[SurfaceGroup], s: Settings) -> "Ent":
        reps = [g.rep for g in groups]
        n = len(groups)
        if n == 0:
            z3 = np.zeros((0, 3))
            z = np.zeros(0)
            return Ent(z.astype(int), z3, z3, z, z, z, z.astype(int), z, z3, z3)
        return Ent(
            kind=np.array([KIND_CODE[r.kind] for r in reps]),
            dir=np.array([r.direction for r in reps]),
            pt=np.array([r.point for r in reps]),
            radius=np.array([r.radius for r in reps]),
            minor=np.array([r.minor_radius for r in reps]),
            half_angle=np.array([r.half_angle for r in reps]),
            convex=np.array([r.convex for r in reps]),
            slack=np.array([s.max_gap(fit_size(r)) + s.interference for r in reps]),
            bmin=np.array([g.bbox[0] for g in groups]),
            bmax=np.array([g.bbox[1] for g in groups]),
        )

    def row(self, i: int) -> "Ent":
        return Ent(*(getattr(self, f)[i : i + 1] for f in Ent.__dataclass_fields__))


def _point_line_dist(p: np.ndarray, a: np.ndarray, d: np.ndarray) -> np.ndarray:
    v = p - a
    return np.linalg.norm(v - (np.sum(v * d, axis=1))[:, None] * d, axis=1)


def _line_line_dist(a1, d1, a2, d2) -> np.ndarray:
    c = np.cross(d1, d2)
    cn = np.linalg.norm(c, axis=1)
    par = cn < 1e-6
    out = np.empty(len(a2))
    w = a2 - a1
    out[par] = _point_line_dist(a2[par], a1[par] if len(a1) == len(a2) else a1, d1[par] if len(d1) == len(d2) else d1)
    np_ = ~par
    out[np_] = np.abs(np.sum(w[np_] * c[np_], axis=1)) / cn[np_]
    return out


def relations(A: Ent, B: Ent) -> dict[str, np.ndarray]:
    """Placement-invariant relations between group A (one row) and groups B (n rows).

    Returns raw values; :func:`relations_agree` knows how each one changes when
    the faces are replaced by their complements.
    """
    n = len(B.kind)
    a_dir = A.dir if len(A.kind) == n else np.repeat(A.dir, n, axis=0)
    a_pt = A.pt if len(A.kind) == n else np.repeat(A.pt, n, axis=0)
    ka = int(A.kind[0])
    out: dict[str, np.ndarray] = {}
    out["dot"] = np.sum(a_dir * B.dir, axis=1)
    has_line_a = ka in (CYL, CONE, TORUS)
    has_point_a = ka in (SPHERE, CONE, TORUS)
    b_line = np.isin(B.kind, (CYL, CONE, TORUS))
    b_point = np.isin(B.kind, (SPHERE, CONE, TORUS))
    b_plane = B.kind == PLANE
    nan = np.full(n, np.nan)

    # signed offset measured along the plane normal of A (when it is defined)
    off = nan.copy()
    if ka == PLANE:
        dotabs = np.abs(out["dot"])
        rel = np.sum((B.pt - a_pt) * a_dir, axis=1)
        ok = (b_plane & (dotabs > 1 - 1e-4)) | (b_line & (dotabs < 1e-4)) | b_point
        off[ok] = rel[ok]
    out["off_a"] = off
    # signed offset measured along the plane normal of B
    off_b = nan.copy()
    if b_plane.any():
        dotabs = np.abs(out["dot"])
        rel = np.sum((a_pt - B.pt) * B.dir, axis=1)
        if ka == PLANE:
            ok = np.zeros(n, dtype=bool)  # already covered by off_a
        elif has_line_a:
            ok = b_plane & (dotabs < 1e-4)
            if has_point_a:
                ok = ok | b_plane
        elif has_point_a:
            ok = b_plane
        else:
            ok = np.zeros(n, dtype=bool)
        off_b[ok] = rel[ok]
    out["off_b"] = off_b
    # line/point distances
    dist = nan.copy()
    if has_line_a:
        m = b_line
        if m.any():
            dist[m] = _line_line_dist(a_pt[m], a_dir[m], B.pt[m], B.dir[m])
        m2 = b_point & ~b_line
        if m2.any():
            dist[m2] = _point_line_dist(B.pt[m2], a_pt[m2], a_dir[m2])
    elif has_point_a:
        m = b_line
        if m.any():
            dist[m] = _point_line_dist(a_pt[m], B.pt[m], B.dir[m])
        m2 = b_point & ~b_line
        if m2.any():
            dist[m2] = np.linalg.norm(B.pt[m2] - a_pt[m2], axis=1)
    out["dist"] = dist
    # apex/centre to apex/centre distance (cones, spheres, tori)
    pp = nan.copy()
    if has_point_a:
        m = b_point
        pp[m] = np.linalg.norm(B.pt[m] - a_pt[m], axis=1)
    out["pp"] = pp
    return out


def relations_agree(sel: dict, cand: dict, sA: Ent, sB: Ent, tolA: float, tolB: np.ndarray, s: Settings) -> np.ndarray:
    """Do candidate relations equal what the complement of the selection would give?"""
    ka = int(sA.kind[0])
    kb = sB.kind  # selected B is a single row too, broadcast
    n = len(cand["dot"])
    ok = np.ones(n, dtype=bool)
    ang = math.sin(math.radians(s.angle_tol_deg)) * 1.5 + 1e-4
    ma, mb = DIR_MODE[ka], DIR_MODE[int(kb[0])]
    if ma != DIR_NONE and mb != DIR_NONE:
        sd = float(sel["dot"][0])
        if ma == DIR_UNSIGNED or mb == DIR_UNSIGNED:
            ok &= np.abs(np.abs(cand["dot"]) - abs(sd)) <= ang
        else:
            f = (-1 if ma == DIR_FLIP else 1) * (-1 if mb == DIR_FLIP else 1)
            ok &= np.abs(cand["dot"] - f * sd) <= ang
    tol = tolA + tolB
    # cone apexes move by gap / sin(half angle) when the fit has a gap
    cone_extra = 0.0
    if ka == CONE:
        cone_extra += tolA / max(math.sin(float(sA.half_angle[0])), 1e-3)
    if int(kb[0]) == CONE:
        cone_extra += float(tolB.max() if np.ndim(tolB) else tolB) / max(math.sin(float(sB.half_angle[0])), 1e-3)
    for key, sign in (("off_a", -1.0), ("off_b", -1.0), ("dist", 1.0), ("pp", 1.0)):
        sv = float(sel[key][0])
        cv = cand[key]
        if math.isnan(sv):
            continue
        t = tol + (cone_extra if key in ("off_a", "off_b", "dist", "pp") and cone_extra else 0.0)
        good = np.abs(cv - sign * sv) <= t + 1e-3
        # a relation that is undefined for the candidate (e.g. planes not parallel) is a mismatch
        good &= ~np.isnan(cv)
        ok &= good
    return ok


def _bbox_far(bmin_a, bmax_a, bmin_b, bmax_b) -> float:
    """Upper bound on the distance between any point of box a and any point of box b."""
    lo = np.minimum(bmin_a, bmin_b)
    hi = np.maximum(bmax_a, bmax_b)
    return float(np.linalg.norm(hi - lo))


def _bbox_gap(bmin_a, bmax_a, bmin_b, bmax_b) -> np.ndarray:
    """Lower bound on the distance between boxes (row a against rows b)."""
    d = np.maximum(0.0, np.maximum(bmin_b - bmax_a, bmin_a - bmax_b))
    return np.linalg.norm(d, axis=1)


def unary_ok(sel: Ent, i: int, cand: Ent, s: Settings) -> np.ndarray:
    k = int(sel.kind[i])
    m = cand.kind == k
    if k == PLANE:
        return m
    m &= cand.convex == -sel.convex[i]
    lo, hi = -s.interference, None

    def fit(r_sel: float, r_cand: np.ndarray, size: float) -> np.ndarray:
        gap = (r_cand - r_sel) if sel.convex[i] > 0 else (r_sel - r_cand)
        return (gap >= lo - 1e-6) & (gap <= s.max_gap(size) + 1e-6)

    if k in (CYL, SPHERE):
        m &= fit(sel.radius[i], cand.radius, 2 * sel.radius[i])
    elif k == CONE:
        m &= np.abs(cand.half_angle - sel.half_angle[i]) <= math.radians(s.angle_tol_deg)
    elif k == TORUS:
        m &= np.abs(cand.radius - sel.radius[i]) <= s.max_gap(2 * sel.radius[i])
        m &= fit(sel.minor[i], cand.minor, 2 * sel.minor[i])
    return m


# --------------------------------------------------------------------------- results
@dataclass
class PairResult:
    selected_faces: list[int]
    instance: int
    instance_name: str
    matched_faces: list[int]  # faces of the partner that are actually touched
    relation: str
    gap_min: float
    gap_max: float
    contact_area: float
    contact_fraction: float


@dataclass
class Match:
    pairs: list[PairResult]
    fit: str  # EXACT | CLEARANCE | INTERFERENCE
    clearance: float  # play for clearance fits, overlap depth for interference
    joint: str
    dof: int
    pose: np.ndarray  # 4x4, selected-part coordinates -> assembly coordinates
    score: float
    collision_volume: float | None = None
    notes: list[str] = field(default_factory=list)
    verified: str = ""  # how far the match was checked

    @property
    def instances(self) -> list[str]:
        seen: list[str] = []
        for p in self.pairs:
            if p.instance_name not in seen:
                seen.append(p.instance_name)
        return seen


# --------------------------------------------------------------------------- matcher
class Matcher:
    def __init__(self, index: AssemblyIndex, settings: Settings | None = None, log=print):
        self.index = index
        self.s = settings or Settings()
        self.log = log
        # False when the search hit Settings.max_leaves: matches may be missing
        self.search_complete = True

    # ---------------------------------------------------------------- public
    def find(
        self,
        selected: list[FaceDesc],
        selected_shape=None,
        exclude: set[int] | None = None,
        only: set[int] | None = None,
    ) -> list[Match]:
        s = self.s
        t_start = time.time()
        self.search_complete = True
        exclude = exclude or set()
        sel_groups = group_surfaces(selected, -1)
        skipped = [d.face_id for d in selected if d.kind == "other"]
        if skipped:
            self.log(f"faces {skipped} are free-form and cannot be matched; ignored")
        if not sel_groups:
            return []
        # candidate groups from every other instance
        cand_groups: list[SurfaceGroup] = []
        kinds_needed = {g.kind for g in sel_groups}
        for i in range(len(self.index.instances)):
            if i in exclude or (only is not None and i not in only):
                continue
            for g in self.index.groups(i):
                if g.kind in kinds_needed:
                    cand_groups.append(g)
        for k, g in enumerate(cand_groups):
            g.gid = k
        self.log(f"{len(sel_groups)} selected surface group(s); {len(cand_groups)} candidate groups in assembly")
        se = Ent.of(sel_groups, s)
        ce = Ent.of(cand_groups, s)
        cand_lists = [np.nonzero(unary_ok(se, i, ce, s))[0] for i in range(len(sel_groups))]
        for i, cl in enumerate(cand_lists):
            self.log(f"  selected group {i} ({sel_groups[i].rep.kind}, faces {sel_groups[i].face_ids}): {len(cl)} unary candidates")
        order = self._order(sel_groups, se, cand_lists)
        sel_rel = {
            (a, b): relations(se.row(a), se.row(b)) for a in range(len(sel_groups)) for b in range(len(sel_groups)) if a != b
        }
        sel_far = {
            (a, b): _bbox_far(se.bmin[a], se.bmax[a], se.bmin[b], se.bmax[b])
            for a in range(len(sel_groups)) for b in range(len(sel_groups)) if a != b
        }
        leaves = self._tree(order, se, ce, cand_lists, sel_rel, sel_far)
        self.log(f"interpretation tree: {len(leaves)} consistent assignment(s) in {time.time() - t_start:.1f}s")
        best: dict[frozenset, Match] = {}
        for assign in leaves:
            key = frozenset((cand_groups[c].inst, cand_groups[c].gid) for c in assign)
            if key in best:
                continue  # same partner faces already verified (symmetric assignment)
            m = self._verify(sel_groups, [cand_groups[c] for c in assign], selected_shape)
            if m is not None:
                best[key] = m
        matches = self._dedupe(list(best.values()))
        matches.sort(key=lambda m: (m.instances, -m.score))
        self.log(f"{len(matches)} match(es) in {time.time() - t_start:.1f}s")
        return matches

    # ---------------------------------------------------------------- search
    def _order(self, groups, se: Ent, cand_lists) -> list[int]:
        """Most selective group first, then the one most constrained by those already placed."""
        n = len(groups)
        remaining = set(range(n))
        first = min(remaining, key=lambda i: (len(cand_lists[i]), -groups[i].area))
        order = [first]
        remaining.remove(first)
        while remaining:
            def score(i):
                # prefer groups with many defined distance relations to those already placed
                defined = 0
                for j in order:
                    r = relations(se.row(j), se.row(i))
                    defined += sum(int(not math.isnan(float(r[k][0]))) for k in ("off_a", "off_b", "dist", "pp"))
                return (-defined, len(cand_lists[i]))
            nxt = min(remaining, key=score)
            order.append(nxt)
            remaining.remove(nxt)
        return order

    def _compat(self, i, j, se: Ent, ce: Ent, cand_lists, sel_rel, sel_far) -> dict[int, np.ndarray]:
        """For each candidate of selected group i, the candidates of group j consistent with it."""
        s = self.s
        CI, CJ = cand_lists[i], cand_lists[j]
        out: dict[int, np.ndarray] = {}
        if not len(CI) or not len(CJ):
            return out
        ang = math.sin(math.radians(s.angle_tol_deg)) * 1.5 + 1e-4
        ki, kj = int(se.kind[i]), int(se.kind[j])
        mi, mj = DIR_MODE[ki], DIR_MODE[kj]
        sd = float(np.dot(se.dir[i], se.dir[j]))
        reach = sel_far[(i, j)] + se.slack[i] + se.slack[j]
        chunk = max(1, 2_000_000 // max(len(CJ), 1))
        for a0 in range(0, len(CI), chunk):
            ci = CI[a0 : a0 + chunk]
            M = np.ones((len(ci), len(CJ)), dtype=bool)
            if mi != DIR_NONE and mj != DIR_NONE:
                D = ce.dir[ci] @ ce.dir[CJ].T
                if mi == DIR_UNSIGNED or mj == DIR_UNSIGNED:
                    M &= np.abs(np.abs(D) - abs(sd)) <= ang
                else:
                    f = (-1 if mi == DIR_FLIP else 1) * (-1 if mj == DIR_FLIP else 1)
                    M &= np.abs(D - f * sd) <= ang
            gap = np.maximum(0.0, np.maximum(ce.bmin[CJ][None] - ce.bmax[ci][:, None], ce.bmin[ci][:, None] - ce.bmax[CJ][None]))
            M &= np.linalg.norm(gap, axis=2) <= reach
            M &= ci[:, None] != CJ[None]
            ra, rb = np.nonzero(M)
            if not len(ra):
                continue
            A = Ent(*(getattr(ce, f)[ci[ra]] for f in Ent.__dataclass_fields__))
            B = Ent(*(getattr(ce, f)[CJ[rb]] for f in Ent.__dataclass_fields__))
            rel = relations(A, B)
            ok = relations_agree(sel_rel[(i, j)], rel, se.row(i), se.row(j), float(se.slack[i]), np.full(len(ra), se.slack[j]), s)
            ra, rb = ra[ok], rb[ok]
            for a in np.unique(ra):
                out[int(ci[a])] = CJ[rb[ra == a]]
        return out

    def _tree(self, order, se: Ent, ce: Ent, cand_lists, sel_rel, sel_far) -> list[list[int]]:
        s = self.s
        n = len(order)
        compat = {}
        for a in range(n):
            for b in range(a + 1, n):
                compat[(order[a], order[b])] = self._compat(order[a], order[b], se, ce, cand_lists, sel_rel, sel_far)
        leaves: list[list[int]] = []
        assign: dict[int, int] = {}

        def rec(level: int) -> None:
            if len(leaves) >= s.max_leaves:
                return
            if level == n:
                leaves.append([assign[i] for i in range(n)])
                return
            j = order[level]
            cands = cand_lists[j]
            for i, ci in assign.items():
                cands = np.intersect1d(cands, compat[(i, j)].get(ci, np.zeros(0, dtype=int)), assume_unique=True)
                if not len(cands):
                    return
            used = set(assign.values())
            for c in cands:
                if int(c) in used:
                    continue
                assign[j] = int(c)
                rec(level + 1)
                del assign[j]

        rec(0)
        if len(leaves) >= s.max_leaves:
            self.search_complete = False
            self.log(f"warning: stopped after {s.max_leaves} assignments; the selection is not selective enough")
        return leaves

    # ---------------------------------------------------------------- pose
    def _rotations(self, sel: list[SurfaceGroup], cand: list[SurfaceGroup]) -> list[tuple[np.ndarray, np.ndarray | None]]:
        """Rotations taking selected directions onto the complement's directions.

        Returns (R, free_axis): free_axis is set when every direction is parallel,
        so a spin about it is left free (sampled later).
        """
        src, dst, unsigned = [], [], []
        for gs, gc in zip(sel, cand):
            k = gs.kind
            if k == SPHERE:
                continue
            ds, dc = gs.rep.direction, gc.rep.direction
            if k == PLANE:
                src.append(ds); dst.append(-dc); unsigned.append(False)
            elif k == CONE:
                src.append(ds); dst.append(dc); unsigned.append(False)
            else:
                src.append(ds); dst.append(dc); unsigned.append(True)
        if not src:
            return [(np.eye(3), None)]
        src_a, dst_a = np.array(src), np.array(dst)
        free_idx = [i for i, u in enumerate(unsigned) if u]
        out: list[tuple[np.ndarray, np.ndarray | None]] = []
        tol = math.radians(self.s.angle_tol_deg) * 2
        for signs in product((1.0, -1.0), repeat=len(free_idx)):
            d = dst_a.copy()
            for k, sg in zip(free_idx, signs):
                d[k] *= sg
            if G.rank_of(src_a, 1e-3) >= 2:
                R = G.kabsch(src_a, d)
                free = None
            else:
                R = G.rotation_between(src_a[0], d[0])
                free = d[0]
            err = np.max(np.arccos(np.clip(np.sum((src_a @ R.T) * d, axis=1), -1, 1)))
            if err > tol:
                continue
            if not any(np.allclose(R, R2, atol=1e-6) for R2, _ in out):
                out.append((R, free))
        return out

    def _translation(self, sel, cand, R):
        """Equalities (coaxial/concentric) and gap rows (planes, cones) for translation t."""
        s = self.s
        A, b = [], []
        Gr, h, lo, hi, gap_owner = [], [], [], [], []
        fixed: dict[int, float] = {}
        for k, (gs, gc) in enumerate(zip(sel, cand)):
            fs, fc = gs.rep, gc.rep
            kind = gs.kind
            size = fit_size(fs)
            if kind == PLANE:
                m = fc.direction
                Gr.append(m); h.append(float(m @ (R @ fs.point - fc.point)))
                lo.append(-s.interference); hi.append(s.max_gap(size))
                gap_owner.append(k)
            elif kind in (CYL, CONE, TORUS):
                d = fc.direction
                P = np.eye(3) - np.outer(d, d)
                A.extend(P); b.extend(P @ (fc.point - R @ fs.point))
                if kind == CYL:
                    fixed[k] = (fc.radius - fs.radius) if fs.convex > 0 else (fs.radius - fc.radius)
                elif kind == TORUS:
                    A.append(d); b.append(float(d @ (fc.point - R @ fs.point)))
                    fixed[k] = (fc.minor_radius - fs.minor_radius) if fs.convex > 0 else (fs.minor_radius - fc.minor_radius)
                else:  # cone: gap along the generator
                    sa = math.sin(fs.half_angle)
                    row = fs.convex * sa * d
                    Gr.append(row); h.append(float(row @ (R @ fs.point - fc.point)))
                    lo.append(-s.interference); hi.append(s.max_gap(size))
                    gap_owner.append(k)
            elif kind == SPHERE:
                A.extend(np.eye(3)); b.extend(fc.point - R @ fs.point)
                fixed[k] = (fc.radius - fs.radius) if fs.convex > 0 else (fs.radius - fc.radius)
        return (
            np.array(A).reshape(-1, 3), np.array(b, dtype=float),
            np.array(Gr).reshape(-1, 3), np.array(h, dtype=float),
            np.array(lo), np.array(hi), gap_owner, fixed,
        )

    def _verify(self, sel: list[SurfaceGroup], cand: list[SurfaceGroup], selected_shape) -> Match | None:
        s = self.s
        best: Match | None = None
        for R0, free_axis in self._rotations(sel, cand):
            if free_axis is None:
                spins, first_wins = [0.0], False
            else:
                spin = self._spin_from_positions(sel, cand, R0, free_axis)
                if spin is not None:
                    # parallel axes at an offset (two pins): the offset fixes the spin
                    spins, first_wins = [spin], False
                else:
                    # everything is coaxial: the faces look the same at any spin, only
                    # the rest of the part (collision) can tell; take the first that clears
                    spins, first_wins = [k * math.pi / 6 for k in range(12)], True
            for spin in spins:
                R = R0 if free_axis is None else G.axis_angle(free_axis, spin) @ R0
                m = self._verify_rotation(sel, cand, R, selected_shape)
                if m is not None and (best is None or m.score > best.score):
                    best = m
                    if first_wins:
                        break
        return best

    @staticmethod
    def _spin_from_positions(sel, cand, R0, axis) -> float | None:
        """Spin about `axis` that lines up off-axis features (axes, sphere centres), if any."""
        P, Q = [], []
        for gs, gc in zip(sel, cand):
            if gs.kind in (CYL, CONE, TORUS, SPHERE):
                P.append(R0 @ gs.rep.point)
                Q.append(gc.rep.point)
        perp = lambda v: v - np.dot(v, axis) * axis  # noqa: E731
        for k in range(1, len(P)):
            vs, vc = perp(P[k] - P[0]), perp(Q[k] - Q[0])
            if np.linalg.norm(vs) > 1e-3 and np.linalg.norm(vc) > 1e-3:
                return math.atan2(float(np.dot(np.cross(vs, vc), axis)), float(np.dot(vs, vc)))
        return None

    def _verify_rotation(self, sel, cand, R, selected_shape) -> Match | None:
        s = self.s
        A, b, Gm, h, lo, hi, owner, fixed = self._translation(sel, cand, R)
        # a reasonable origin: selected centroid onto candidate centroid
        cs = np.mean([g.rep.centroid for g in sel], axis=0)
        cc = np.mean([g.rep.centroid for g in cand], axis=0)
        t_guess = cc - R @ cs
        if len(A):
            N = G.null_space(A, 1e-6)
            # least squares on the equalities, staying near the guess along free directions
            t0 = t_guess + np.linalg.lstsq(A, b - A @ t_guess, rcond=None)[0]
            resid = np.abs(A @ t0 - b)
            if resid.size and resid.max() > max(s.max_gap(fit_size(g.rep)) for g in sel) + s.interference:
                return None
        else:
            N = np.eye(3)
            t0 = t_guess
        for v in fixed.values():
            if v < -s.interference - 1e-6:
                return None
        k = N.shape[1]
        GN = Gm @ N if len(Gm) else np.zeros((0, k))
        g0 = Gm @ t0 + h if len(Gm) else np.zeros(0)
        BIG = 1e4
        z_bounds = [(-BIG, BIG)] * k
        z0 = np.zeros(k)
        # largest achievable smallest gap: >= 0 means the faces can all clear, < 0 is forced overlap
        u = _max_min_gap(GN, g0)
        if u < -s.interference - 1e-6:
            return None
        lo = np.full(len(g0), max(-s.interference, min(0.0, u)))
        if len(Gm) and k:
            # seat the part: every gap inside its window, total gap as small as possible
            res = linprog(
                c=GN.sum(axis=0), A_ub=np.vstack([GN, -GN]), b_ub=np.concatenate([hi - g0, g0 - lo]),
                bounds=z_bounds, method="highs",
            )
            if res.status != 0:
                return None
            z0 = res.x
        elif len(Gm):
            if np.any(g0 < lo - 1e-6) or np.any(g0 > hi + 1e-6):
                return None
        # directions (in z) that change no gap: the free slide directions
        F = G.null_space(GN, 1e-6) if k else np.zeros((0, 0))
        if F.size:
            z0 = z0 - F @ (F.T @ z0)  # stay near the guess along free directions
        t_base = t0 + N @ z0
        free_dirs = (N @ F) if F.size else np.zeros((3, 0))
        if not self._footprints_ok(sel, cand, R, t_base, free_dirs):
            return None
        depth = max([0.0, -u] + [-v for v in fixed.values()])
        placed = self._best_position(sel, cand, R, t_base, free_dirs, Gm, h, fixed, owner, selected_shape, depth)
        if placed is None:
            return None
        t, contacts, collision = placed
        gap_ranges = self._gap_ranges(GN, g0, lo, z_bounds)
        if gap_ranges is None:
            return None
        return self._classify(sel, cand, R, t, contacts, gap_ranges, owner, fixed, collision, u)

    def _footprints_ok(self, sel, cand, R, t_base, free_dirs) -> bool:
        """Cheap test with bounding boxes: can every pair overlap at one common position?

        Along free slide directions each pair allows a range of shifts and the
        ranges must intersect; across them the boxes must already overlap.
        """
        T = G.make_T(R, t_base)
        tol = 2 * self.s.clearance_abs + 0.1
        nf = free_dirs.shape[1]
        Q = G.null_space(free_dirs.T, 1e-9) if nf else np.eye(3)
        lo = np.full(nf, -math.inf)
        hi = np.full(nf, math.inf)
        for gs, gc in zip(sel, cand):
            b0, b1 = gs.bbox
            corners = np.array([[x, y, z] for x in (b0[0], b1[0]) for y in (b0[1], b1[1]) for z in (b0[2], b1[2])])
            a = G.apply(T, corners)
            c0, c1 = gc.bbox
            cc = np.array([[x, y, z] for x in (c0[0], c1[0]) for y in (c0[1], c1[1]) for z in (c0[2], c1[2])])
            for q in Q.T:
                pa, pc = a @ q, cc @ q
                if pa.max() < pc.min() - tol or pa.min() > pc.max() + tol:
                    return False
            for k in range(nf):
                f = free_dirs[:, k]
                pa, pc = a @ f, cc @ f
                lo[k] = max(lo[k], pc.min() - pa.max() - tol)
                hi[k] = min(hi[k], pc.max() - pa.min() + tol)
        return bool(np.all(lo <= hi))

    def _gap_ranges(self, GN, g0, lo, z_bounds):
        """For each gap row: (lowest, highest) gap reachable without any face overlapping."""
        s = self.s
        n = len(g0)
        k = GN.shape[1] if GN.ndim == 2 else 0
        out = []
        if n == 0:
            return out
        if k == 0:
            return [(float(g), float(g)) for g in g0]
        A_ub = -GN
        b_ub = g0 - lo
        for i in range(n):
            r = []
            for sign in (1.0, -1.0):
                res = linprog(c=sign * GN[i], A_ub=A_ub, b_ub=b_ub, bounds=z_bounds, method="highs")
                if res.status != 0:
                    return None
                r.append(float(GN[i] @ res.x + g0[i]))
            lo_i, hi_i = r
            if hi_i - lo_i > 1.0:
                # does the maximum only stop at the search box? then nothing opposes this face
                big = [(2 * a, 2 * b) for a, b in z_bounds]
                res = linprog(c=-GN[i], A_ub=A_ub, b_ub=b_ub, bounds=big, method="highs")
                if res.status == 0 and float(GN[i] @ res.x + g0[i]) > hi_i + 1e-6:
                    hi_i = math.inf
            out.append((lo_i, hi_i))
        return out

    # ---------------------------------------------------------------- contact
    def _contact(self, gs: SurfaceGroup, gc: SurfaceGroup, T: np.ndarray, tol: float):
        """Overlap of a selected group (moved by T) with a candidate group.

        Samples of the selected faces are tested against the partner faces and
        the other way round; each sample carries its share of area, so the sums
        are overlap areas. Returns (area, fraction of the smaller group, fraction
        of the selected group, touched partner face ids, contact points).
        """
        ps, ws, _ = gs.samples()
        pc, wc, ic = gc.samples()
        if not len(ps) or not len(pc):
            return 0.0, 0.0, 0.0, set(), np.zeros((0, 3))
        ps_t = G.apply(T, ps)
        in_c, owner_c = gc.contains(ps_t, tol)
        in_s, _ = gs.contains(G.apply(G.invert(T), pc), tol)
        area = max(float(ws[in_c].sum()), float(wc[in_s].sum()))
        frac = min(1.0, area / max(min(gs.area, gc.area), 1e-9))
        sel_frac = min(1.0, area / max(gs.area, 1e-9))
        touched = {gc.faces[o].face_id for o in set(owner_c[in_c].tolist())}
        touched |= {gc.faces[o].face_id for o in set(ic[in_s].tolist())}
        pts = np.vstack([ps_t[in_c], pc[in_s]])
        return area, frac, sel_frac, touched, pts

    def _coarse_cover(self, gs: SurfaceGroup, gc: SurfaceGroup, T: np.ndarray, tol: float) -> float:
        """Quick estimate of the selected group's covered fraction from a few samples."""
        ps, ws, _ = gs.samples()
        if not len(ps):
            return 0.0
        step = max(1, len(ps) // 24)
        p, w = ps[::step], ws[::step]
        inside, _ = gc.contains(G.apply(T, p), tol)
        return float(w[inside].sum() / max(w.sum(), 1e-12))

    def _pair_tol(self, k, gap_now, fixed) -> float:
        g = fixed.get(k, gap_now.get(k, 0.0))
        return abs(g) + 0.02 + 0.01

    def _best_position(self, sel, cand, R, t_base, free_dirs, Gm, h, fixed, owner, selected_shape, depth=0.0):
        """Pick a position along the free slide directions where every pair overlaps."""
        s = self.s
        positions = [t_base]
        nf = free_dirs.shape[1]
        if nf:
            # shift range along each free direction where each pair's footprints overlap
            T0 = G.make_T(R, t_base)
            ranges = []
            for f in free_dirs.T:
                lo_s, hi_s = -math.inf, math.inf
                for gs, gc in zip(sel, cand):
                    ps, _, _ = gs.samples()
                    pc, _, _ = gc.samples()
                    if not len(ps) or not len(pc):
                        return None
                    a = G.apply(T0, ps) @ f
                    c = pc @ f
                    lo_s = max(lo_s, c.min() - a.max())
                    hi_s = min(hi_s, c.max() - a.min())
                if lo_s > hi_s + 1e-6:
                    return None  # the faces never all touch at the same position
                ranges.append((lo_s, hi_s))
            grids = [np.linspace(a, b, 9 if nf == 1 else 5) for a, b in ranges]
            positions = []
            for combo in product(*grids):
                positions.append(t_base + free_dirs @ np.array(combo))
        scored = []
        for t in positions:
            T = G.make_T(R, t)
            gap_now = {}
            if len(Gm):
                gv = Gm @ t + h
                for gi, k in enumerate(owner):
                    gap_now[k] = float(gv[gi])
            tols = [self._pair_tol(k, gap_now, fixed) for k in range(len(sel))]
            # cheap pass first: a few samples of every selected group must land on its partner
            if any(
                self._coarse_cover(gs, gc, T, tols[k]) < 0.5 * s.min_selected
                for k, (gs, gc) in enumerate(zip(sel, cand))
            ):
                continue
            contacts = []
            ok = True
            for k, (gs, gc) in enumerate(zip(sel, cand)):
                area, frac, sel_frac, touched, pts = self._contact(gs, gc, T, tols[k])
                contacts.append((area, frac, touched, pts))
                if frac < s.min_contact or sel_frac < s.min_selected:
                    ok = False
                    break
            if ok:
                worst = min(c[1] for c in contacts)
                scored.append((worst, sum(c[0] for c in contacts), t, contacts))
        if not scored:
            return None
        scored.sort(key=lambda x: (-round(x[0], 2), -x[1]))
        for worst, _, t, contacts in scored[:6]:
            collision = None
            if s.check_collision and selected_shape is not None:
                area = sum(c[0] for c in contacts)
                collision = self._collision(selected_shape, G.make_T(R, t), {g.inst for g in cand}, area, depth)
                if collision is not None and collision[0] > collision[1]:
                    continue
            return t, contacts, collision
        return None

    def _collision(self, shape, T, insts, contact_area: float, depth: float):
        """(common volume, allowed volume) between the moved part and the matched parts.

        Faces that only touch give (numerically) zero common volume. An
        interference fit drawn with overlap depth d over contact area A gives
        about A*d, so that much (plus a small numerical margin) is allowed.
        """
        from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
        from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform

        try:
            moved = BRepBuilderAPI_Transform(shape, G.matrix_to_trsf(T), True).Shape()
            v_sel = volume_of(shape)
            total = 0.0
            for i in insts:
                common = BRepAlgoAPI_Common(moved, self.index.instances[i].shape)
                if not common.IsDone():
                    return None
                total += volume_of(common.Shape())
            v_min = min([v_sel] + [self.index.volume(i) for i in insts])
            allowed = contact_area * (depth + 0.005) * 1.5 + self.s.collision_frac * v_min
            return total, allowed
        except Exception:  # noqa: BLE001 - Boolean failures on messy models are not fatal
            return None

    # ---------------------------------------------------------------- classify
    def _classify(self, sel, cand, R, t, contacts, gap_ranges, owner, fixed, collision, min_gap) -> Match:
        s = self.s
        pairs = []
        plays = []
        overlap = 0.0
        notes = []
        rng_of = {k: gap_ranges[i] for i, k in enumerate(owner)}
        T = G.make_T(R, t)
        for k, (gs, gc) in enumerate(zip(sel, cand)):
            area, frac, touched, _ = contacts[k]
            touched = set(touched) | self._other_pieces(gs, gc, T)
            if k in fixed:
                gmin = gmax = fixed[k]
                plays.append(max(0.0, fixed[k]))
                overlap = max(overlap, -fixed[k])
            else:
                gmin, gmax = rng_of[k]
                if math.isfinite(gmax):
                    plays.append(gmax - gmin)
            inst = self.index.instances[gc.inst]
            gmin = 0.0 if abs(gmin) < 5e-7 else gmin  # no "-0.000" in reports
            pairs.append(
                PairResult(
                    selected_faces=gs.face_ids,
                    instance=gc.inst,
                    instance_name=inst.name,
                    matched_faces=sorted(touched) or gc.face_ids,
                    relation=_relation_name(gs, gc, gmin, gmax, s),
                    gap_min=round(gmin, 4),
                    gap_max=round(gmax, 4) if math.isfinite(gmax) else math.inf,
                    contact_area=round(area, 3),
                    contact_fraction=round(frac, 3),
                )
            )
        # interference: can every gap be made non-negative at the same time?
        if gap_ranges:
            overlap = max(overlap, -min_gap)
        if overlap > s.exact_tol:
            fit, value = "INTERFERENCE", overlap
        else:
            play = max(plays) if plays else 0.0
            fit, value = ("EXACT", play) if play <= s.exact_tol else ("CLEARANCE", play)
        pts = [c[3] for c in contacts if len(c[3])]
        nrm = []
        for k, (gs, gc) in enumerate(zip(sel, cand)):
            if len(contacts[k][3]):
                nrm.append(gc.rep.normals_at(contacts[k][3]))
        joint, dof = classify_joint(np.vstack(pts), np.vstack(nrm)) if pts else ("unknown", -1)
        score = min(c[1] for c in contacts) + 1e-6 * sum(c[0] for c in contacts)
        if collision is not None:
            verified = "no overlap with the matched part (Boolean check); rest of assembly not checked"
        elif s.check_collision:
            verified = "geometry only: collision check failed or had no part shape"
        else:
            verified = "geometry only: collision check switched off"
        return Match(
            pairs=pairs, fit=fit, clearance=round(value, 4), joint=joint, dof=dof,
            pose=G.make_T(R, t), score=score,
            collision_volume=None if collision is None else round(collision[0], 4), notes=notes,
            verified=verified,
        )

    def _other_pieces(self, gs: SurfaceGroup, gc: SurfaceGroup, T: np.ndarray) -> set[int]:
        """Faces of the same part on the same surface, not connected to the matched group,
        that the placed selected faces also touch (a rail top interrupted by a slot)."""
        out: set[int] = set()
        ps, _, _ = gs.samples()
        if not len(ps):
            return out
        pts = G.apply(T, ps)
        for g in self.index.groups(gc.inst):
            if g is gc or not same_surface(g.rep, gc.rep):
                continue
            inside, owner = g.contains(pts, 0.05)
            out |= {g.faces[o].face_id for o in set(owner[inside].tolist())}
        return out

    def _dedupe(self, matches: list[Match]) -> list[Match]:
        """Drop a match whose partner faces are a subset of a better match on the same faces."""
        out: list[Match] = []
        for m in sorted(matches, key=lambda m: -m.score):
            key = {(p.instance, f) for p in m.pairs for f in p.matched_faces}
            dup = False
            for o in out:
                okey = {(p.instance, f) for p in o.pairs for f in p.matched_faces}
                if key <= okey or okey <= key:
                    if np.allclose(m.pose[:3, 3], o.pose[:3, 3], atol=1.0):
                        dup = True
                        break
            if not dup:
                out.append(m)
        return out


def _max_min_gap(GN: np.ndarray, g0: np.ndarray) -> float:
    """Largest achievable value of the smallest gap (capped at 0) over free translations z."""
    if not len(g0):
        return 0.0
    k = GN.shape[1]
    if k == 0:
        return float(min(0.0, np.min(g0)))
    c = np.zeros(k + 1)
    c[-1] = -1.0
    A_ub = np.hstack([-GN, np.ones((len(g0), 1))])
    res = linprog(c=c, A_ub=A_ub, b_ub=g0, bounds=[(-1e4, 1e4)] * k + [(None, 0.0)], method="highs")
    return float(res.x[-1]) if res.status == 0 else -math.inf


def _relation_name(gs: SurfaceGroup, gc: SurfaceGroup, gmin: float, gmax: float, s: Settings) -> str:
    k = gs.kind
    touching = gmin <= s.exact_tol
    if k == PLANE:
        if not math.isfinite(gmax):
            return "coincident (plane on plane, can be pushed into contact)"
        if gmax <= s.exact_tol:
            return "coincident (plane on plane)"
        return f"parallel planes, gap {gmin:.3f}..{gmax:.3f} mm"
    if k == CYL:
        return "concentric (cylinder in cylinder)" + ("" if abs(gmin) <= s.exact_tol else f", radial gap {gmin:.3f} mm")
    if k == CONE:
        return "coaxial cones (taper)" + ("" if touching else f", gap {gmin:.3f} mm")
    if k == SPHERE:
        return "concentric spheres" + ("" if abs(gmin) <= s.exact_tol else f", radial gap {gmin:.3f} mm")
    if k == TORUS:
        return "coaxial tori" + ("" if abs(gmin) <= s.exact_tol else f", gap {gmin:.3f} mm")
    return "?"
