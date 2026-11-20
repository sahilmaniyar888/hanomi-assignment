"""End-to-end checks on the synthetic assemblies (see examples/make_test_assemblies.py).

Every selection in data/synthetic/manifest.json carries what must be found:
how many matches, on which parts, with which fit and joint. Distractors in
each assembly must not appear.
"""

from __future__ import annotations

import json
from collections import Counter
from pathlib import Path

import pytest

from automate.cli import run_match

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = json.loads((ROOT / "data" / "synthetic" / "manifest.json").read_text(encoding="utf-8"))

CASES = [
    pytest.param(name, sc["file"], sel, id=f"{name}: {sel['label']}")
    for name, sc in MANIFEST.items()
    for sel in sc["selections"]
]


def short(name: str) -> str:
    return name.split("/")[-1]


@pytest.mark.parametrize("name,file,sel", CASES)
def test_scenario(name, file, sel):
    _, matches, _ = run_match(str(ROOT / file), sel["faces"], instance=sel["instance"], render=False, log=lambda *a: None)
    exp = sel["expect"]
    found = [(m.fit, m.clearance, m.joint, [short(n) for n in m.instances]) for m in matches]
    assert len(matches) == exp["count"], found
    if "parts" in exp:
        got = Counter(p for m in matches for p in {short(n) for n in m.instances})
        assert got == Counter(exp["parts"]), found
    if "fit" in exp:
        assert all(m.fit == exp["fit"] for m in matches), found
    if "fits" in exp:
        for m in matches:
            fit, value = exp["fits"][short(m.instances[0])]
            assert m.fit == fit, found
            assert m.clearance == pytest.approx(value, abs=0.02), found
    if "fit_counts" in exp:
        assert Counter(m.fit for m in matches) == Counter(exp["fit_counts"]), found
    if "joint" in exp:
        assert all(m.joint == exp["joint"] for m in matches), found
