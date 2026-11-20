"""Pictures of the result: a PNG (matplotlib) and a GLB scene (trimesh).

Colours: the selected faces are blue, the faces they mate with are red, the
selected part placed at each match is drawn as a translucent blue ghost.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopLoc import TopLoc_Location

from . import geometry as G
from .step_io import faces_of

BLUE = (0.16, 0.42, 0.85)
RED = (0.86, 0.18, 0.15)
GREY = (0.72, 0.73, 0.75)


def mesh_faces(shape, deflection: float | None = None) -> list[tuple[np.ndarray, np.ndarray]]:
    """Per-face (vertices, triangles) in shape coordinates, face order = face ids."""
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib

    if deflection is None:
        b = Bnd_Box()
        BRepBndLib.Add_s(shape, b)
        x0, y0, z0, x1, y1, z1 = b.Get()
        deflection = max(0.01, 0.002 * float(np.linalg.norm([x1 - x0, y1 - y0, z1 - z0])))
    BRepMesh_IncrementalMesh(shape, deflection, False, 0.3, True)
    out = []
    for f in faces_of(shape):
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is None:
            out.append((np.zeros((0, 3)), np.zeros((0, 3), dtype=int)))
            continue
        trsf = loc.Transformation()
        v = np.array([[p.X(), p.Y(), p.Z()] for p in (tri.Node(i).Transformed(trsf) for i in range(1, tri.NbNodes() + 1))])
        t = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)], dtype=int) - 1
        out.append((v, t))
    return out


class Scene:
    """Collects coloured triangles; writes PNG and GLB."""

    def __init__(self):
        self.items: list[tuple[np.ndarray, np.ndarray, tuple, float]] = []  # verts, tris, rgb, alpha

    def add_shape(self, shape, T: np.ndarray | None = None, highlight: dict[int, tuple] | None = None,
                  base=GREY, alpha=1.0, only_highlight=False):
        highlight = highlight or {}
        for fid, (v, t) in enumerate(mesh_faces(shape), start=1):
            if not len(t):
                continue
            if only_highlight and fid not in highlight:
                continue
            vv = G.apply(T, v) if T is not None else v
            self.items.append((vv, t, highlight.get(fid, base), alpha))

    def bounds(self, highlighted_only=True) -> tuple[np.ndarray, np.ndarray]:
        pts = [v for v, _, c, _ in self.items if (not highlighted_only or c != GREY)]
        if not pts:
            pts = [v for v, _, _, _ in self.items]
        P = np.vstack(pts)
        return P.min(0), P.max(0)

    def png(self, path: str | Path, title: str = "", views=None, focus=None):
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection

        views = views or [(25, -60)]
        focus = focus or [self.bounds()]
        n = len(focus)
        cols = min(n, 3)
        rows = (n + cols - 1) // cols
        fig = plt.figure(figsize=(5.5 * cols, 5.5 * rows), dpi=100)
        light = np.array([0.4, -0.5, 0.75])
        light /= np.linalg.norm(light)
        for k, (lo, hi) in enumerate(focus):
            ax = fig.add_subplot(rows, cols, k + 1, projection="3d")
            c = (lo + hi) / 2
            r = max(float(np.max(hi - lo)) / 2 * 1.15, 1e-3)
            # matplotlib does not depth-sort between objects: draw context parts as
            # light ghosts first and the coloured faces on top so they stay visible
            ax.computed_zorder = False
            ordered = sorted(self.items, key=lambda it: it[2] != GREY)
            for v, t, rgb, alpha in ordered:
                if rgb == GREY:
                    alpha = min(alpha, 0.5 if k == 0 else 0.15)
                tri = v[t]
                cen = tri.mean(axis=1)
                keep = np.all((cen >= c - r * 1.3) & (cen <= c + r * 1.3), axis=1)
                tri = tri[keep]
                if not len(tri):
                    continue
                nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
                nn = np.linalg.norm(nrm, axis=1, keepdims=True)
                nrm = nrm / np.where(nn > 0, nn, 1)
                shade = 0.55 + 0.45 * np.abs(nrm @ light)
                rgba = np.clip(np.array(rgb)[None, :] * shade[:, None], 0, 1)
                rgba = np.hstack([rgba, np.full((len(rgba), 1), alpha)])
                pc = Poly3DCollection(tri, facecolors=rgba, edgecolors="none", linewidths=0)
                pc.set_zorder(1 if rgb == GREY else (3 if alpha < 1 else 5))
                ax.add_collection3d(pc)
            ax.set_xlim(c[0] - r, c[0] + r)
            ax.set_ylim(c[1] - r, c[1] + r)
            ax.set_zlim(c[2] - r, c[2] + r)
            ax.set_box_aspect((1, 1, 1))
            elev, azim = views[k] if k < len(views) else views[0]
            ax.view_init(elev=elev, azim=azim)
            ax.set_axis_off()
            if k == 0 and title:
                ax.set_title(title, fontsize=9)
            elif k > 0:
                ax.set_title(f"match {k}", fontsize=9)
        fig.tight_layout()
        fig.savefig(str(path))
        plt.close(fig)

    def glb(self, path: str | Path):
        import trimesh

        scene = trimesh.Scene()
        for k, (v, t, rgb, alpha) in enumerate(self.items):
            m = trimesh.Trimesh(vertices=v, faces=t, process=False)
            col = (np.array(list(rgb) + [alpha]) * 255).astype(np.uint8)
            m.visual = trimesh.visual.ColorVisuals(m, face_colors=np.tile(col, (len(t), 1)))
            scene.add_geometry(m, node_name=f"item{k}")
        scene.export(str(path))
