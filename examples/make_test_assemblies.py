"""Build the synthetic test assemblies (STEP) and a manifest of face selections.

Each scenario is a small assembly built with build123d around one classic
machine element, with distractors that must NOT match. After writing the STEP
file the script reads it back with the same loader the matcher uses and picks
the selected face ids by geometry, so the ids in ``manifest.json`` are the ids
a user would see with ``python -m automate faces``.

    python examples/make_test_assemblies.py            # writes data/synthetic/
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
from build123d import (
    Axis,
    Box,
    BuildPart,
    BuildSketch,
    Compound,
    Cylinder,
    Plane,
    Polygon,
    Pos,
    Rot,
    SlotOverall,
    Sphere,
    export_step,
    extrude,
    revolve,
)

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from automate.matcher import AssemblyIndex  # noqa: E402
from automate.step_io import read_assembly  # noqa: E402

OUT = ROOT / "data" / "synthetic"


def labelled(shape, name):
    shape.label = name
    return shape


def save(name: str, parts: list) -> Path:
    OUT.mkdir(parents=True, exist_ok=True)
    asm = Compound(children=parts)
    asm.label = name
    path = OUT / f"{name}.step"
    export_step(asm, str(path))
    return path


# ------------------------------------------------------------------ scenarios
def chuck4():
    """4-jaw independent chuck: four jaw screws, each with an 8 mm square socket."""
    body = Cylinder(60, 40)
    screws = []
    for k in range(4):
        ang = 90 * k
        # screw along +X before rotation: bore in the body, square socket at the rim end
        s = Pos(45, 0, 0) * Rot(0, 90, 0) * Cylinder(8, 30)
        s = s - Pos(60 - 5, 0, 0) * Box(10, 8, 8)
        body = body - Pos(45, 0, 0) * Rot(0, 90, 0) * Cylinder(8, 30)
        screws.append(labelled(Rot(0, 0, ang) * s, f"jaw_screw_{k + 1}"))
    body = labelled(body, "chuck_body")
    # key: 8 mm square drive (14 long), round shank, T bar; it lies beside the chuck
    key = Box(8, 8, 14) + Pos(0, 0, 7 + 20) * Cylinder(7, 40) + Pos(0, 0, 47) * Rot(90, 0, 0) * Cylinder(4, 100)
    key = labelled(Pos(160, 0, 0) * key, "chuck_key")
    # distractors
    plate = Pos(0, 160, 0) * Box(40, 40, 10)
    boss = labelled(plate + Pos(0, 160, 10) * Box(8, 8, 10), "square_boss")  # a block, not a socket
    big = labelled(Pos(0, -160, 0) * Box(40, 40, 20) - Pos(0, -160, 5) * Box(9.5, 9.5, 10), "loose_square_socket")
    rnd = labelled(Pos(-160, 0, 0) * Box(40, 40, 20) - Pos(-160, 0, 5) * Cylinder(4, 10), "round_socket")
    return [body, *screws, key, boss, big, rnd]


def stadium(length, width, height):
    return extrude(SlotOverall(length, width), amount=height)


def keyed_shaft():
    """Shaft with a 32 mm form-A keyseat and a too-short 17 mm one, a hub with a keyway, a key."""
    shaft = Rot(0, 90, 0) * Cylinder(15, 120)  # along X
    shaft = shaft - Pos(-25, 0, 11) * stadium(32, 8, 10)  # keyseat 4 deep
    shaft = shaft - Pos(30, 0, 11) * stadium(17, 8, 10)  # same width, too short for the key
    shaft = labelled(shaft, "shaft")
    hub = Pos(0, 200, 0) * (Rot(0, 90, 0) * Cylinder(30, 40) - Rot(0, 90, 0) * Cylinder(15, 40) - Pos(0, 0, 15) * Box(40, 8, 6.6))
    hub = labelled(hub, "hub")
    key = labelled(Pos(0, -100, 0) * stadium(32, 8, 7), "key_form_a")
    return [shaft, hub, key]


def vice():
    """Bench vice: sliding jaw rides a 20 mm rail with 0.2 mm each side; plus two other rails."""
    # base plate 25 thick and fixed jaw 30 thick: a 20.4 channel would also
    # (correctly) fit over any 20 mm thick plate edge or block
    body = Pos(0, 0, -2.5) * Box(200, 60, 25) + Pos(0, 0, 15) * Box(150, 20, 10) + Pos(-85, 0, 30) * Box(30, 60, 40)
    body = labelled(body, "vice_body")
    jaw = Pos(20, 0, 25) * (Box(40, 50, 30) - Pos(0, 0, -10) * Box(40, 20.4, 10))
    jaw = labelled(jaw, "sliding_jaw")
    tight = labelled(Pos(0, 200, -2.5) * (Box(200, 60, 25) + Pos(0, 0, 17.5) * Box(150, 20.4, 10)), "tight_rail")
    narrow = labelled(Pos(0, -200, -2.5) * (Box(200, 60, 25) + Pos(0, 0, 17.5) * Box(150, 19.0, 10)), "narrow_rail")
    return [body, jaw, tight, narrow]


def d_shaft(r, e, length=40):
    c = Cylinder(r, length)
    return c - Pos(0, e + 10, 0) * Box(4 * r, 20, length + 2)


def pulley_shaft():
    """Pulley with a D bore; a matching D shaft, a round shaft, a D shaft with the flat too high, a bigger shaft."""
    motor = labelled(Box(60, 60, 60) + Pos(0, 0, 50) * d_shaft(7, 5.5), "motor")
    pulley = Pos(200, 0, 0) * (Cylinder(25, 20) - d_shaft(7, 5.5, 22))
    pulley = labelled(pulley, "pulley")
    rnd = labelled(Pos(0, 150, 0) * (Box(40, 40, 20) + Pos(0, 0, 30) * Cylinder(7, 40)), "round_shaft")
    e6 = labelled(Pos(0, 300, 0) * (Box(40, 40, 20) + Pos(0, 0, 30) * d_shaft(7, 6.0)), "d_shaft_flat_too_high")
    big = labelled(Pos(0, 450, 0) * (Box(40, 40, 20) + Pos(0, 0, 30) * Cylinder(8, 40)), "shaft_16mm")
    # a plain 14 mm bore: fits every 14 mm shaft, D or round
    idler = labelled(Pos(200, 150, 0) * (Cylinder(25, 20) - Cylinder(7, 22)), "idler_round_bore")
    return [motor, pulley, rnd, e6, big, idler]


def _groove_pulley(r_out, half_groove_deg, depth=12.0, top_width=13.0, width=20.0):
    """Pulley about Z with one V groove; flanks make half_groove_deg with the radial plane."""
    t = math.tan(math.radians(half_groove_deg))
    r_bot = r_out - depth
    w_bot = top_width - 2 * depth * t
    pts = [
        (10, -width / 2), (r_out, -width / 2), (r_out, -top_width / 2),
        (r_bot, -w_bot / 2), (r_bot, w_bot / 2), (r_out, top_width / 2),
        (r_out, width / 2), (10, width / 2),
    ]
    with BuildPart() as p:
        with BuildSketch(Plane.XZ):
            Polygon(*[(x, -z) for x, z in pts], align=None)
        revolve(axis=Axis.Z)
    return p.part


def _belt_ring(r_out, half_groove_deg, depth=12.0, top_width=13.0, bottom_gap=2.0, overhang=2.0):
    """Belt section that seats on the groove flanks, clear of the groove bottom."""
    t = math.tan(math.radians(half_groove_deg))
    r_in = r_out - depth + bottom_gap
    r_top = r_out + overhang
    def w(r):  # groove width at radius r
        return top_width - 2 * (r_out - r) * t
    pts = [(r_in, -w(r_in) / 2), (r_top, -w(r_top) / 2), (r_top, w(r_top) / 2), (r_in, w(r_in) / 2)]
    with BuildPart() as p:
        with BuildSketch(Plane.XZ):
            Polygon(*[(x, -z) for x, z in pts], align=None)
        revolve(axis=Axis.Z)
    return p.part


def vbelt():
    """V-belt seated in a 40 deg groove; a bigger 40 deg pulley and a 34 deg (SPZ) pulley must not match."""
    a = labelled(_groove_pulley(60, 20), "pulley_60_40deg")
    belt = labelled(_belt_ring(60, 20), "v_belt")
    b = labelled(Pos(300, 0, 0) * _groove_pulley(80, 20), "pulley_80_40deg")
    c = labelled(Pos(-300, 0, 0) * _groove_pulley(60, 17), "pulley_60_34deg")
    return [a, belt, b, c]


def ball_joint():
    """Ball stud r10 and three sockets: r10 (exact), r10.2 (clearance), r12 (too loose)."""
    stud = Sphere(10) + Pos(0, 0, 15) * Cylinder(4, 20) + Pos(0, 0, 27) * Box(20, 20, 6)
    stud = labelled(Pos(0, 0, 100) * stud, "ball_stud")
    socks = []
    for k, r in enumerate((10.0, 10.2, 12.0)):
        x = 60 * k
        s = Pos(x, 0, -10) * Box(40, 40, 20) - Pos(x, 0, 0) * Sphere(r)
        socks.append(labelled(s, f"socket_r{r:g}"))
    return [stud, *socks]


def press_fit():
    """Pin of 10.03 mm in 10 mm holes (interference), a 10.5 mm hole (clearance), a 12 mm hole (too loose)."""
    pin = labelled(Pos(0, 100, 10) * Cylinder(5.015, 20), "pin_10_03")
    block = Box(160, 40, 20)
    for x, r in ((-60, 5.0), (-20, 5.0), (20, 5.25), (60, 6.0)):
        block = block - Pos(x, 0, 0) * Cylinder(r, 20)
    block = labelled(block, "block")
    return [pin, block]


SCENARIOS = {
    "chuck4": chuck4,
    "keyed_shaft": keyed_shaft,
    "vice": vice,
    "pulley_shaft": pulley_shaft,
    "vbelt": vbelt,
    "ball_joint": ball_joint,
    "press_fit": press_fit,
}


# ------------------------------------------------------------------ selections
def _faces(index, inst_name):
    inst = next(i for i in index.instances if i.name.endswith("/" + inst_name) or i.name == inst_name)
    return inst, index.descs(inst.index)


def selections(name: str, path: Path) -> list[dict]:
    """Pick face ids by geometry on the instance the user would click on."""
    index = AssemblyIndex(read_assembly(path))
    sels = []

    def add(label, part, ids, expect):
        sels.append({"label": label, "instance": part, "faces": sorted(ids), "expect": expect})

    if name == "chuck4":
        inst, ds = _faces(index, "chuck_key")
        ids = [d.face_id for d in ds if d.kind == "plane" and abs(d.direction[2]) < 1e-6 and d.centroid[2] < 7]
        add("key square drive (4 faces)", inst.name, ids,
            {"count": 4, "fit": "EXACT", "joint": "prismatic", "parts": [f"jaw_screw_{k}" for k in range(1, 5)]})
    elif name == "keyed_shaft":
        inst, ds = _faces(index, "key_form_a")
        sides = [d.face_id for d in ds if d.kind == "plane" and abs(abs(d.direction[1]) - 1) < 1e-6]
        ends = [d.face_id for d in ds if d.kind == "cylinder"]
        bottom = [d.face_id for d in ds if d.kind == "plane" and d.direction[2] < -0.99]
        add("key sides + round ends + bottom", inst.name, sides + ends + bottom,
            {"count": 1, "fit": "EXACT", "joint": "rigid", "parts": ["shaft"]})
        # the 17 mm keyseat has the right width, but the 32 mm key would pass through
        # shaft metal to sit in it, so the collision check rejects it
        add("key sides only", inst.name, sides,
            {"count": 2, "fit": "EXACT", "parts": ["shaft", "hub"]})
    elif name == "vice":
        inst, ds = _faces(index, "sliding_jaw")
        ceiling = [d.face_id for d in ds if d.kind == "plane" and d.direction[2] < -0.99 and abs(d.point[2] - 20) < 1e-6]
        sides = [d.face_id for d in ds if d.kind == "plane" and abs(abs(d.direction[1]) - 1) < 1e-6 and abs(abs(d.point[1]) - 10.2) < 1e-6]
        add("jaw channel: ceiling + 2 sides", inst.name, ceiling + sides,
            {"count": 2, "fits": {"vice_body": ["CLEARANCE", 0.4], "tight_rail": ["EXACT", 0.0]},
             "joint": "prismatic"})
    elif name == "pulley_shaft":
        inst, ds = _faces(index, "pulley")
        bore = [d.face_id for d in ds if d.kind == "cylinder" and d.convex < 0]
        flat = [d.face_id for d in ds if d.kind == "plane" and abs(abs(d.direction[1]) - 1) < 1e-6]
        add("D bore: cylinder + flat", inst.name, bore + flat,
            {"count": 1, "fit": "EXACT", "joint": "prismatic", "parts": ["motor"]})
        inst2, ds2 = _faces(index, "idler_round_bore")
        bore2 = [d.face_id for d in ds2 if d.kind == "cylinder" and d.convex < 0]
        add("round bore only", inst2.name, bore2,
            {"count": 3, "joint": "cylindrical", "parts": ["motor", "round_shaft", "d_shaft_flat_too_high"]})
    elif name == "vbelt":
        inst, ds = _faces(index, "v_belt")
        flanks = [d.face_id for d in ds if d.kind == "cone"]
        add("belt flanks (2 cones)", inst.name, flanks,
            {"count": 1, "fit": "EXACT", "joint": "revolute", "parts": ["pulley_60_40deg"]})
    elif name == "ball_joint":
        inst, ds = _faces(index, "ball_stud")
        ball = [d.face_id for d in ds if d.kind == "sphere"]
        add("ball", inst.name, ball,
            {"count": 2, "fits": {"socket_r10": ["EXACT", 0.0], "socket_r10.2": ["CLEARANCE", 0.2]},
             "joint": "spherical"})
    elif name == "press_fit":
        inst, ds = _faces(index, "pin_10_03")
        cyl = [d.face_id for d in ds if d.kind == "cylinder"]
        add("pin cylinder", inst.name, cyl,
            {"count": 3, "fit_counts": {"INTERFERENCE": 2, "CLEARANCE": 1}, "joint": "cylindrical"})
    return sels


def main() -> None:
    manifest = {}
    for name, fn in SCENARIOS.items():
        path = save(name, fn())
        manifest[name] = {"file": f"data/synthetic/{path.name}", "selections": selections(name, path)}
        print(f"{name}: {path.name}", [(s["label"], s["faces"]) for s in manifest[name]["selections"]])
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
