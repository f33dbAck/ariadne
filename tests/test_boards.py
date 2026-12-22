"""End to end: solve the example boards, verify them in KiCad, then break them
on purpose and make sure the breakage is noticed. Needs KiCad and shapely."""
import copy
import json
import pathlib
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).parent.parent
sys.path.insert(0, str(ROOT / "adapters/kicad"))
from verify import verify  # noqa: E402

ENGINE = ROOT / "target/release/ariadne"
BOARDS = ["tiny", "filter_2layer", "filter_4layer"]


@pytest.fixture(scope="session")
def designs(tmp_path_factory):
    d = tmp_path_factory.mktemp("designs")
    for b in BOARDS:
        subprocess.run([ENGINE, "solve", ROOT / f"examples/{b}.json", "-o", d / f"{b}.json"], check=True)
    return {b: json.loads((d / f"{b}.json").read_text()) for b in BOARDS}


def judge(design, tmp_path, circuit=None):
    """What the engine says, and what the independent verification says."""
    f, c = tmp_path / "board.json", tmp_path / "circuit.json"
    f.write_text(json.dumps(design))
    c.write_text(json.dumps(circuit or design["circuit"]))
    p = subprocess.run([ENGINE, "check", f], capture_output=True, text=True)
    return {v["rule"] for v in json.loads(p.stdout)}, verify(f, c, tmp_path / "out")


@pytest.mark.parametrize("board", BOARDS)
def test_board_passes(designs, board, tmp_path):
    circuit = json.loads((ROOT / f"examples/{board}.json").read_text())
    rules, r = judge(designs[board], tmp_path, circuit)
    assert rules == set()
    assert r["kicad_errors"] == [] and r["wiring"] == [] and r["files"] == []
    # Every part has a label that KiCad finds no fault with.
    assert designs[board]["measures"]["labels_placed"] == len(circuit["parts"])
    assert [w for w in r["kicad_warnings"] if "silk" in w] == []


@pytest.mark.parametrize("board, limit", [("tiny", 60), ("filter_2layer", 230), ("filter_4layer", 230)])
def test_shrunk_board_passes(board, limit, tmp_path):
    f = tmp_path / "small.json"
    subprocess.run([ENGINE, "shrink", ROOT / f"examples/{board}.json", "-o", f, "--attempts", "64", "--steps", "40000"], check=True)
    d = json.loads(f.read_text())
    circuit = json.loads((ROOT / f"examples/{board}.json").read_text())
    rules, r = judge(d, tmp_path, circuit)
    assert rules == set() and r["kicad_errors"] == [] and r["wiring"] == []
    assert d["measures"]["board_area_mm2"] < limit
    # Marks printed by two neighbouring parts may still touch; labels may not.
    assert [w for w in r["kicad_warnings"] if "silk" in w and "Reference" in w] == []


def track(net, a, b, width=0.2, layer="F.Cu"):
    return {"op": "add_track", "net": net, "layer": layer, "width": width, "path": [a, b]}


# Free space in the lower right corner of the filter board.
@pytest.mark.parametrize("ops, rule, kicad", [
    ([track("IN", [34, 28], [36, 28]), track("AMP", [34, 28.30], [36, 28.30])], "clearance", "[clearance]"),
    ([track("IN", [34, 29.7], [36, 29.7])], "edge_clearance", "[copper_edge_clearance]"),
    ([track("IN", [34, 28], [36, 28], 0.12)], "track_width", "[track_width]"),
    ([{"op": "add_via", "net": "GND", "at": [35, 28]}, {"op": "add_via", "net": "GND", "at": [35.5, 28]}], "hole_to_hole", "[hole_near_hole]"),
])
def test_broken_rule_is_noticed_by_both(designs, tmp_path, ops, rule, kicad):
    d = copy.deepcopy(designs["filter_4layer"])
    d["operations"] += ops
    rules, r = judge(d, tmp_path)
    assert rules == {rule}
    assert any(e.startswith(kicad) for e in r["kicad_errors"]), r["kicad_errors"]


def test_gap_at_the_limit_is_accepted_by_both(designs, tmp_path):
    d = copy.deepcopy(designs["filter_4layer"])
    d["operations"] += [track("IN", [34, 28], [36, 28]), track("AMP", [34, 28.35], [36, 28.35])]
    rules, r = judge(d, tmp_path)
    # The loose ends are unconnected, which only KiCad cares about.
    assert rules == set() and not [e for e in r["kicad_errors"] if "unconnected_items" not in e]


def test_short_is_noticed(designs, tmp_path):
    d = copy.deepcopy(designs["filter_4layer"])
    # From pin 1 of the input connector straight to pin 1 of the output's.
    at = {o["ref"]: [o["x"], o["y"]] for o in d["operations"] if o["op"] == "place_part"}
    d["operations"].append(track("IN", at["J2"], at["J3"], layer="B.Cu"))
    rules, r = judge(d, tmp_path)
    assert "short" in rules
    assert r["kicad_errors"] and r["wiring"]


@pytest.mark.parametrize("kind", ["add_track", "add_via"])
def test_missing_copper_is_noticed(designs, tmp_path, kind):
    d = copy.deepcopy(designs["filter_4layer"])
    ops = d["operations"]
    ops.remove(next(o for o in ops if o["op"] == kind and (kind == "add_track" or o["net"] == "GND")))
    rules, r = judge(d, tmp_path)
    assert rules == {"not_connected"}
    assert r["wiring"]


def test_wrong_wiring_is_noticed_even_if_kicad_is_happy(designs, tmp_path):
    d = designs["filter_4layer"]
    c = copy.deepcopy(d["circuit"])
    nets = {n["name"]: n["pins"] for n in c["nets"]}
    nets["INV"].remove("U1.4"), nets["VREF"].remove("U1.3")
    nets["INV"].append("U1.3"), nets["VREF"].append("U1.4")
    _, r = judge(d, tmp_path, c)
    assert r["kicad_errors"] == [] and len(r["wiring"]) == 4


def test_flipped_part_lands_where_the_engine_says(designs, tmp_path):
    d = copy.deepcopy(designs["tiny"])
    d["operations"] = [o for o in d["operations"] if o["op"] != "add_track"]
    for o in d["operations"]:
        if o["op"] == "place_part" and o["ref"] != "J1":
            o["side"] = "bottom"
            o["rot"] = 90
    _, r = judge(d, tmp_path)  # the exporter stops if any pad is misplaced
    assert not any("short" in e for e in r["kicad_errors"])


def test_a_large_board_made_of_blocks_passes(tmp_path):
    f, c = tmp_path / "uno.json", ROOT / "examples/uno/uno.json"
    subprocess.run([ENGINE, "solve", c, "-o", f, "--attempts", "40", "--margin", "0.6", "--block-attempts", "16"], check=True)
    rules, r = judge(json.loads(f.read_text()), tmp_path, json.loads(c.read_text()))
    assert rules == set()
    assert r["kicad_errors"] == [] and r["wiring"] == [] and r["files"] == []
