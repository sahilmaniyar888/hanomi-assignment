"""Command line: list parts and faces, extract a part, find where faces mate.

    python -m automate parts    ASSEMBLY.stp
    python -m automate faces    ASSEMBLY.stp --instance "Key"
    python -m automate faces    PART.stp
    python -m automate extract  ASSEMBLY.stp --instance "Key" -o key.step
    python -m automate match    ASSEMBLY.stp --part key.step --faces 2 4 16 18 -o results/chuck_key
    python -m automate match    ASSEMBLY.stp --instance "Key" --faces 2 4 16 18 -o results/chuck_key
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

from .matcher import AssemblyIndex, Match, Matcher, Settings
from .step_io import Instance, faces_of, read_assembly, read_part, shape_signature, write_part
from .surfaces import describe_faces


def find_instance(instances: list[Instance], name: str) -> Instance:
    exact = [i for i in instances if i.name == name]
    if exact:
        return exact[0]
    hits = [i for i in instances if name.lower() in i.name.lower()]
    if not hits:
        raise SystemExit(f"no instance matching '{name}'. Use the 'parts' command to list them.")
    if len(hits) > 1:
        names = "\n  ".join(h.name for h in hits[:20])
        print(f"'{name}' matches {len(hits)} instances, using the first:\n  {names}", file=sys.stderr)
    return hits[0]


def cmd_parts(a) -> None:
    for inst in read_assembly(a.assembly):
        print(f"{inst.index:4d}  {len(faces_of(inst.prototype)):5d} faces  {inst.name}")


def cmd_faces(a) -> None:
    if a.instance:
        inst = find_instance(read_assembly(a.file), a.instance)
        idx = AssemblyIndex([inst])
        descs = idx.descs(0)
        print(f"# {inst.name}")
    else:
        descs = describe_faces(faces_of(read_part(a.file)))
    for d in descs:
        print(f"{d.face_id:5d}  area {d.area:10.3f}  {d.summary()}")


def cmd_extract(a) -> None:
    inst = find_instance(read_assembly(a.assembly), a.instance)
    write_part(inst.shape, a.output)
    print(f"wrote {inst.name} ({len(faces_of(inst.prototype))} faces) to {a.output}")


def match_to_dict(m: Match) -> dict:
    def num(x):
        return None if (isinstance(x, float) and not math.isfinite(x)) else x

    return {
        "parts": m.instances,
        "fit": m.fit,
        "clearance_mm": m.clearance,
        "joint": m.joint,
        "degrees_of_freedom": m.dof,
        "pairs": [
            {
                "selected_faces": p.selected_faces,
                "part": p.instance_name,
                "matched_faces": p.matched_faces,
                "relation": p.relation,
                "gap_min_mm": num(p.gap_min),
                "gap_max_mm": num(p.gap_max),
                "contact_area_mm2": p.contact_area,
                "contact_fraction": p.contact_fraction,
            }
            for p in m.pairs
        ],
        "pose": np.round(m.pose, 6).tolist(),
        "collision_volume_mm3": m.collision_volume,
        "verified": m.verified,
        "notes": m.notes,
    }


def format_report(title: str, selected, matches: list[Match], complete: bool = True) -> str:
    lines = [f"# {title}", ""]
    lines.append("Selected faces:")
    for d in selected:
        lines.append(f"  {d.face_id:4d}  {d.summary()}")
    lines.append("")
    lines.append(f"{len(matches)} match(es)")
    if not complete:
        lines.append("SEARCH INCOMPLETE: hit the assignment cap, some matches may be missing; select more faces")
    for k, m in enumerate(matches, 1):
        clr = "" if m.fit == "EXACT" else f" {m.clearance:.3f} mm"
        lines.append(f"\n[{k}] {m.fit}{clr}, {m.joint} ({m.dof} DOF) on {', '.join(m.instances)}")
        for p in m.pairs:
            lines.append(
                f"    selected {p.selected_faces} -> {p.instance_name} faces {p.matched_faces}: "
                f"{p.relation}; contact {p.contact_area:.1f} mm2 ({p.contact_fraction:.0%})"
            )
        lines.append(f"    checked: {m.verified}")
        for n in m.notes:
            lines.append(f"    note: {n}")
    return "\n".join(lines) + "\n"


def run_match(
    assembly: str,
    face_ids: list[int],
    part: str | None = None,
    instance: str | None = None,
    out: str | None = None,
    render: bool = True,
    settings: Settings | None = None,
    allow_same_part: bool = False,
    log=print,
) -> tuple[list, list[Match], AssemblyIndex]:
    t0 = time.time()
    instances = read_assembly(assembly)
    log(f"read {len(instances)} part instances from {assembly} in {time.time() - t0:.1f}s")
    index = AssemblyIndex(instances)
    exclude: set[int] = set()
    if instance:
        sel_inst = find_instance(instances, instance)
        descs = index.descs(sel_inst.index)
        shape = sel_inst.shape
        exclude.add(sel_inst.index)
        title = f"{Path(assembly).name}: faces {face_ids} of {sel_inst.name}"
    else:
        shape = read_part(part)
        descs = describe_faces(faces_of(shape))
        sig = shape_signature(shape)
        # the selected part is usually also in the assembly: do not match it against itself
        same = [i for i in range(len(instances)) if index.signature(i) == sig]
        if same and not allow_same_part:
            exclude.update(same)
            log("excluding the selected part's own instance(s): " + ", ".join(instances[i].name for i in same))
        title = f"{Path(assembly).name}: faces {face_ids} of {Path(part).name}"
    bad = [f for f in face_ids if f < 1 or f > len(descs)]
    if bad:
        raise SystemExit(f"face ids {bad} out of range 1..{len(descs)}")
    selected = [descs[f - 1] for f in face_ids]
    matcher = Matcher(index, settings or Settings(), log=log)
    matches = matcher.find(selected, selected_shape=shape, exclude=exclude)
    report = format_report(title, selected, matches, matcher.search_complete)
    if out:
        outp = Path(out)
        outp.mkdir(parents=True, exist_ok=True)
        (outp / "report.txt").write_text(report, encoding="utf-8")
        payload = {
            "assembly": str(Path(assembly).name),
            "selected_part": instance or str(Path(part).name),
            "selected_faces": face_ids,
            "search_complete": matcher.search_complete,
            "settings": vars(matcher.s),
            "matches": [match_to_dict(m) for m in matches],
        }
        (outp / "matches.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
        if render:
            render_result(index, shape, selected, matches, outp, title)
    return selected, matches, index


def render_result(index: AssemblyIndex, shape, selected, matches: list[Match], outp: Path, title: str) -> None:
    from .render import BLUE, RED, Scene

    scene = Scene()
    sel_ids = {d.face_id: BLUE for d in selected}
    scene.add_shape(shape, highlight=sel_ids)
    hl: dict[int, dict[int, tuple]] = {}
    for m in matches:
        for p in m.pairs:
            hl.setdefault(p.instance, {}).update({f: RED for f in p.matched_faces})
    for i, faces in hl.items():
        scene.add_shape(index.instances[i].shape, highlight=faces)
    # ghosts: the selected faces placed at every match
    for m in matches:
        scene.add_shape(shape, T=m.pose, highlight=sel_ids, alpha=0.35, only_highlight=True)
    focus = [scene.bounds()]
    for m in matches[:4]:
        P = []
        for p in m.pairs:
            for d in index.descs(p.instance):
                if d.face_id in p.matched_faces:
                    P += [d.bbox_min, d.bbox_max]
        P = np.array(P)
        lo, hi = P.min(0), P.max(0)
        pad = max(float(np.max(hi - lo)) * 0.6, 5.0)
        focus.append((lo - pad, hi + pad))
    scene.png(outp / "render.png", title=f"{len(matches)} match(es). blue: selected, red: mates", focus=focus)
    scene.glb(outp / "scene.glb")


def cmd_match(a) -> None:
    if not a.part and not a.instance:
        raise SystemExit("give --part PART.stp or --instance NAME")
    s = Settings(
        clearance_abs=a.clearance, clearance_rel=a.clearance_rel, interference=a.interference,
        exact_tol=a.exact_tol, check_collision=not a.no_collision,
    )
    selected, matches, _ = run_match(
        a.assembly, a.faces, part=a.part, instance=a.instance, out=a.output, render=not a.no_render,
        settings=s, allow_same_part=a.allow_same_part,
    )
    print()
    print(format_report("result", selected, matches))


def main(argv=None) -> None:
    p = argparse.ArgumentParser(prog="automate", description="Find where selected faces mate in a STEP assembly.")
    sub = p.add_subparsers(dest="cmd", required=True)

    sp = sub.add_parser("parts", help="list the part instances of an assembly")
    sp.add_argument("assembly")
    sp.set_defaults(fn=cmd_parts)

    sp = sub.add_parser("faces", help="list face ids with their surface type and parameters")
    sp.add_argument("file", help="part STEP, or assembly STEP with --instance")
    sp.add_argument("--instance", help="instance name (substring) inside the assembly")
    sp.set_defaults(fn=cmd_faces)

    sp = sub.add_parser("extract", help="write one assembly instance to its own STEP file")
    sp.add_argument("assembly")
    sp.add_argument("--instance", required=True)
    sp.add_argument("-o", "--output", required=True)
    sp.set_defaults(fn=cmd_extract)

    sp = sub.add_parser("match", help="find every place the selected faces fit")
    sp.add_argument("assembly")
    sp.add_argument("--part", help="STEP file of the part the faces are on")
    sp.add_argument("--instance", help="or: the part instance inside the assembly")
    sp.add_argument("--faces", type=int, nargs="+", required=True, help="face ids (1-based, see 'faces')")
    sp.add_argument("-o", "--output", help="folder for report.txt, matches.json, render.png, scene.glb")
    sp.add_argument("--clearance", type=float, default=0.5, help="largest gap still called a fit, mm (default 0.5)")
    sp.add_argument("--clearance-rel", type=float, default=0.03, help="or this fraction of the feature diameter (default 0.03)")
    sp.add_argument("--interference", type=float, default=0.05, help="largest overlap still called a fit, mm")
    sp.add_argument("--exact-tol", type=float, default=0.01, help="play below this is EXACT, mm")
    sp.add_argument("--no-collision", action="store_true", help="skip the Boolean pass-through check")
    sp.add_argument("--no-render", action="store_true")
    sp.add_argument("--allow-same-part", action="store_true", help="also search other copies of the selected part")
    sp.set_defaults(fn=cmd_match)

    a = p.parse_args(argv)
    a.fn(a)


if __name__ == "__main__":
    main()
