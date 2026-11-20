"""Moving the whole assembly must not change what is found."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.TopLoc import TopLoc_Location

from automate.matcher import AssemblyIndex, Matcher
from automate.step_io import read_assembly

ROOT = Path(__file__).resolve().parents[1]


def _run(move: gp_Trsf | None):
    insts = read_assembly(ROOT / "data" / "synthetic" / "chuck4.step")
    if move is not None:
        for inst in insts:
            inst.location = TopLoc_Location(move).Multiplied(inst.location)
    index = AssemblyIndex(insts)
    key = next(i for i in insts if i.name.endswith("chuck_key"))
    descs = index.descs(key.index)
    sel = [d for d in descs if d.kind == "plane" and d.area < 120 and abs(d.area - 112) < 1e-3]
    matches = Matcher(index, log=lambda *a: None).find(sel, selected_shape=key.shape, exclude={key.index})
    return sorted((m.instances[0].split("/")[-1], m.fit, m.joint, round(m.clearance, 3)) for m in matches), matches


def test_rigid_motion_of_assembly_changes_nothing():
    base, _ = _run(None)
    t = gp_Trsf()
    t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 2, 3)), math.radians(37))
    t2 = gp_Trsf()
    t2.SetTranslation(gp_Vec(250, -80, 1000))
    moved, matches = _run(t2.Multiplied(t))
    assert len(base) == 4
    assert moved == base
    # the pose still takes the key into the moved sockets: a proper rotation
    for m in matches:
        R = m.pose[:3, :3]
        assert np.allclose(R @ R.T, np.eye(3), atol=1e-9)
        assert np.linalg.det(R) > 0
