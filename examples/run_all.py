"""Run every test selection and write report.txt, matches.json, render.png, scene.glb.

    python examples/run_all.py              # synthetic assemblies + the lathe (if present)
    python examples/run_all.py --synthetic  # synthetic only
    python examples/run_all.py --lathe      # lathe only

Results go to results/<case>/.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from automate.cli import run_match  # noqa: E402

LATHE = ROOT / "data" / "WM290V_RedrawStart.stp"

# (case name, instance in the lathe, face ids, what it is)
LATHE_CASES = [
    ("lathe_chuck_key", "Key.1", [2, 4, 16, 18], "chuck key square drive -> pinion sockets"),
    ("lathe_taper_bush_1210", "1210 TL 20 PILOT BORE", [3, 8], "taper-lock bush outer taper -> 80 mm pulley"),
    ("lathe_taper_bush_1610", "1610x38mm", [5, 6], "taper-lock bush outer taper -> 180 mm pulley"),
]


def slug(s: str) -> str:
    return re.sub(r"[^a-z0-9]+", "_", s.lower()).strip("_")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument("--lathe", action="store_true")
    a = ap.parse_args()
    do_syn = a.synthetic or not a.lathe
    do_lathe = a.lathe or not a.synthetic
    summary = []
    if do_syn:
        manifest = json.loads((ROOT / "data" / "synthetic" / "manifest.json").read_text(encoding="utf-8"))
        for name, sc in manifest.items():
            for sel in sc["selections"]:
                case = f"{name}__{slug(sel['label'])}"
                t = time.time()
                _, ms, _ = run_match(str(ROOT / sc["file"]), sel["faces"], instance=sel["instance"],
                                     out=str(ROOT / "results" / case), log=lambda *x: None)
                summary.append((case, len(ms), time.time() - t, ms))
                print(f"{case}: {len(ms)} match(es) in {time.time() - t:.1f}s")
    if do_lathe:
        if not LATHE.exists():
            print(f"skipping lathe cases: {LATHE} not found (see README for the download)")
        for case, inst, faces, what in LATHE_CASES if LATHE.exists() else []:
            t = time.time()
            _, ms, _ = run_match(str(LATHE), faces, instance=inst, out=str(ROOT / "results" / case), log=lambda *x: None)
            summary.append((case, len(ms), time.time() - t, ms))
            print(f"{case} ({what}): {len(ms)} match(es) in {time.time() - t:.1f}s")
    print()
    for case, n, dt, ms in summary:
        fits = ", ".join(f"{m.fit} {m.clearance:g} {m.joint} on {m.instances[0].split('/')[-1]}" for m in ms)
        print(f"{case:55s} {n}  {dt:6.1f}s  {fits}")


if __name__ == "__main__":
    main()
