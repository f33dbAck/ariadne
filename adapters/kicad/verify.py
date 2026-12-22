"""Exports a design to KiCad and checks the result without trusting the engine.

  python3 verify.py DESIGN.json CIRCUIT.json OUT_DIR

1. KiCad's own rule check must report no errors and no unconnected pads.
2. The copper in the saved board is traced shape by shape, ignoring net names,
   and must link exactly the pins that the original circuit links.
3. KiCad must write the manufacturing files.
Exits with 1 if anything fails. Needs KiCad 7 or later and shapely.
"""
import json
import os
import pathlib
import re
import subprocess
import sys

import shapely
from shapely.geometry import LineString, Point, Polygon

HERE = pathlib.Path(__file__).resolve().parent
KICAD_PYTHON = os.environ.get("KICAD_PYTHON", "/usr/bin/python3")
TOUCH = 0.003  # KiCad's curves are drawn as polygons this close to the truth


def run(*cmd):
    p = subprocess.run([str(c) for c in cmd], cwd=HERE, capture_output=True, text=True)
    if p.returncode:
        raise RuntimeError(f"{pathlib.Path(str(cmd[1])).name} failed: {(p.stderr or p.stdout).strip()[-500:]}")


def drc_problems(report):
    """Splits KiCad's report into errors and warnings."""
    errors, warnings = [], []
    for block in re.split(r"\n(?=\[)", report)[1:]:
        severity = re.search(r"Severity: (\w+)", block)
        title = block.splitlines()[0]
        places = " / ".join(re.findall(r"@\(.*", block))
        (warnings if severity and severity[1] == "warning" else errors).append(f"{title} {places}")
    if "** End of Report **" not in report or not re.search(r"Found \d+ unconnected pads", report):
        errors.append("KiCad's report is incomplete")
    return errors, warnings


def traced_groups(items):
    """Groups of pins joined by copper."""
    shapes, owner = [], []
    for i, it in enumerate(items):
        for layer, s in it["layers"].items():
            if "line" in s:
                (a, b), r = s["line"], s["width"] / 2
                drawn = [(Point(a) if a == b else LineString([a, b])).buffer(r, quad_segs=32)]
            else:
                drawn = [shapely.make_valid(Polygon(q)) for q in s["polygons"]]
            shapes += [(layer, q) for q in drawn]
            owner += [i] * len(drawn)
    root = list(range(len(items)))

    def find(i):
        while root[i] != i:
            root[i] = root[root[i]]
            i = root[i]
        return i

    for layer in {s[0] for s in shapes}:
        idx = [k for k, s in enumerate(shapes) if s[0] == layer]
        geo = [shapes[k][1] for k in idx]
        for a, b in shapely.STRtree(geo).query(geo, predicate="dwithin", distance=TOUCH).T:
            root[find(owner[idx[a]])] = find(owner[idx[b]])
    groups = {}
    for i, it in enumerate(items):
        if it["pin"]:
            groups.setdefault(find(i), set()).add(it["pin"])
    return {frozenset(g) for g in groups.values()}


def circuit_groups(circuit):
    pins = {f"{q['ref']}.{d['num']}" for q in circuit["parts"] for d in circuit["footprints"][q["footprint"]]["pads"]}
    nets = [frozenset(n["pins"]) for n in circuit["nets"] if n["pins"]]
    return set(nets) | {frozenset([q]) for q in pins - set().union(*nets)}


def verify(design, circuit, out):
    design, out = pathlib.Path(design).resolve(), pathlib.Path(out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    board = out / f"{design.stem}.kicad_pcb"
    report, copper = out / "drc.txt", out / "copper.json"
    run(KICAD_PYTHON, HERE / "export_board.py", design, board)
    run(KICAD_PYTHON, HERE / "read_board.py", board, report, copper)
    errors, warnings = drc_problems(report.read_text())
    want, got = circuit_groups(json.loads(pathlib.Path(circuit).read_text())), traced_groups(json.loads(copper.read_text()))
    wrong = [f"copper links {sorted(g)}, which the circuit doesn't" for g in got - want]
    wrong += [f"the circuit links {sorted(g)}, but the copper doesn't" for g in want - got]
    fab = out / "gerbers"
    fab.mkdir(exist_ok=True)
    names = [la["name"] for la in json.loads(design.read_text())["circuit"]["layers"]]
    extra = ["F.Mask", "B.Mask", "F.Paste", "B.Paste", "F.Silkscreen", "B.Silkscreen", "Edge.Cuts"]
    run("kicad-cli", "pcb", "export", "gerbers", "-l", ",".join(names + extra), "-o", f"{fab}/", board)
    run("kicad-cli", "pcb", "export", "drill", "-o", f"{fab}/", board)
    missing = []
    if len(list(fab.glob("*_Cu.g*"))) != len(names) or not list(fab.glob("*.drl")):
        missing.append(f"expected {len(names)} copper files and a drill file in {fab}")
    copper.unlink()
    return {"kicad_errors": errors, "wiring": wrong, "files": missing, "kicad_warnings": warnings}


if __name__ == "__main__":
    r = verify(*sys.argv[1:4])
    bad = False
    for name in ("kicad_errors", "wiring", "files"):
        print(f"{name}: {'ok' if not r[name] else ''}")
        for line in r[name]:
            bad = True
            print("  ", line)
    kinds = {}
    for w in r["kicad_warnings"]:
        k = re.match(r"\[(\w+)\]", w)[1]
        kinds[k] = kinds.get(k, 0) + 1
    print("kicad_warnings:", kinds or "none")
    sys.exit(bad)
