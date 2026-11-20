"""Reading STEP files into part instances with stable face numbering.

An assembly is flattened into leaf instances. Each instance keeps:
  * a name path (e.g. "TOS Svitavy 125/Pinion M1.8 10T:2"),
  * the shared part prototype it refers to (so three pinions share one part id),
  * its placement baked into the geometry.

Face ids are 1-based indices into ``TopExp.MapShapes(prototype, FACE)``.
They are the same for every instance of a part and for the part written out on
its own with :func:`write_part`, so a face id picked on a part file means the
same face inside the assembly.
"""

from __future__ import annotations

import hashlib
from dataclasses import dataclass, field
from pathlib import Path

from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence, TDF_Tool
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Face, TopoDS_Shape
from OCP.TopTools import TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool


def faces_of(shape: TopoDS_Shape) -> list[TopoDS_Face]:
    """Faces in MapShapes order; index 0 is face id 1."""
    fmap = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
    return [TopoDS.Face_s(fmap.FindKey(i)) for i in range(1, fmap.Extent() + 1)]


def face_adjacency(shape: TopoDS_Shape) -> list[set[int]]:
    """For each face (0-based, MapShapes order) the faces sharing an edge with it."""
    fmap = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
    emap = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(shape, TopAbs_EDGE, TopAbs_FACE, emap)
    adj: list[set[int]] = [set() for _ in range(fmap.Extent())]
    for e in range(1, emap.Extent() + 1):
        ids = []
        for f in emap.FindFromIndex(e):
            k = fmap.FindIndex(f)
            if k > 0:
                ids.append(k - 1)
        for a in ids:
            for b in ids:
                if a != b:
                    adj[a].add(b)
    return adj


def volume_of(shape: TopoDS_Shape) -> float:
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    return abs(props.Mass())


def area_of(shape: TopoDS_Shape) -> float:
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(shape, props)
    return props.Mass()


def shape_signature(shape: TopoDS_Shape) -> str:
    """Placement-independent fingerprint: face count, area and volume.

    Used to recognise the same part when it arrives as a separate file.
    """
    n_faces = len(faces_of(shape))
    key = f"{n_faces}|{area_of(shape):.3f}|{volume_of(shape):.3f}"
    return hashlib.sha1(key.encode()).hexdigest()[:12]


@dataclass
class Instance:
    """One placed occurrence of a part."""

    index: int
    name: str  # full path of instance names
    part_name: str
    part_id: str  # shared by every instance of the same prototype
    prototype: TopoDS_Shape = field(repr=False)
    location: TopLoc_Location = field(repr=False)

    @property
    def shape(self) -> TopoDS_Shape:
        return self.prototype.Moved(self.location)

    def faces(self) -> list[TopoDS_Face]:
        """Placed faces, same order (and ids) as the prototype."""
        return [TopoDS.Face_s(f.Moved(self.location)) for f in faces_of(self.prototype)]


def _label_name(label: TDF_Label) -> str:
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return ""


def _label_entry(label: TDF_Label) -> str:
    s = TCollection_AsciiString()
    TDF_Tool.Entry_s(label, s)
    return s.ToCString()


def read_assembly(path: str | Path) -> list[Instance]:
    """Flatten a STEP assembly into placed leaf instances."""
    path = str(path)
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(False)
    reader.SetLayerMode(False)
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise IOError(f"could not read STEP file {path}")
    if not reader.Transfer(doc):
        raise IOError(f"could not transfer STEP file {path}")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    instances: list[Instance] = []
    name_count: dict[str, int] = {}

    def visit(label: TDF_Label, loc: TopLoc_Location, path_names: list[str]) -> None:
        ref = TDF_Label()
        if XCAFDoc_ShapeTool.IsReference_s(label):
            XCAFDoc_ShapeTool.GetReferredShape_s(label, ref)
            loc = loc.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(label))
            inst_name = _label_name(label)
            if not inst_name or inst_name.startswith("=>"):
                inst_name = _label_name(ref)
            visit_part(ref, loc, path_names + [inst_name])
        else:
            visit_part(label, loc, path_names + [_label_name(label)])

    def visit_part(label: TDF_Label, loc: TopLoc_Location, path_names: list[str]) -> None:
        if XCAFDoc_ShapeTool.IsAssembly_s(label):
            comps = TDF_LabelSequence()
            XCAFDoc_ShapeTool.GetComponents_s(label, comps, False)
            for i in range(1, comps.Length() + 1):
                visit(comps.Value(i), loc, path_names)
            return
        proto = XCAFDoc_ShapeTool.GetShape_s(label)
        if proto.IsNull() or not faces_of(proto):
            return
        part_name = _label_name(label) or "part"
        generic = {"SOLID", "COMPOUND", "SHELL", "COMPSOLID"}
        parts = [p for p in path_names if p]
        while len(parts) > 1 and parts[-1] in generic:
            parts.pop()
        full = "/".join(parts)
        n = name_count.get(full, 0)
        name_count[full] = n + 1
        if n:
            full = f"{full}#{n + 1}"
        instances.append(
            Instance(
                index=len(instances),
                name=full,
                part_name=part_name,
                part_id=_label_entry(label),
                prototype=proto,
                location=loc,
            )
        )

    for i in range(1, roots.Length() + 1):
        visit(roots.Value(i), TopLoc_Location(), [])
    # keep the document alive for as long as the shapes are used
    for inst in instances:
        inst._doc = doc  # type: ignore[attr-defined]
    return instances


def read_part(path: str | Path) -> TopoDS_Shape:
    """Read a single-part STEP file as one shape (all solids together)."""
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise IOError(f"could not read STEP file {path}")
    reader.TransferRoots()
    shape = reader.OneShape()
    if shape.IsNull():
        raise IOError(f"no geometry in {path}")
    return shape


def write_part(shape: TopoDS_Shape, path: str | Path) -> None:
    writer = STEPControl_Writer()
    writer.Transfer(shape, STEPControl_AsIs)
    if writer.Write(str(path)) != IFSelect_RetDone:
        raise IOError(f"could not write {path}")


def count_solids(shape: TopoDS_Shape) -> int:
    smap = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_SOLID, smap)
    return smap.Extent()
