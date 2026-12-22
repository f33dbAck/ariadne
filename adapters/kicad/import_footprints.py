"""Reads KiCad footprints and prints them in the engine's circuit format.

Run with KiCad's Python:
  /usr/bin/python3 import_footprints.py LIB:NAME [LIB:NAME ...]
"""
import json
import os
import sys

import pcbnew

LIB = os.environ.get("KICAD_FOOTPRINTS", "/usr/share/kicad/footprints")
SHAPES = {
    pcbnew.PAD_SHAPE_RECT: "rect",
    pcbnew.PAD_SHAPE_ROUNDRECT: "roundrect",
    pcbnew.PAD_SHAPE_OVAL: "oval",
    pcbnew.PAD_SHAPE_CIRCLE: "circle",
}


def mm(v):
    return round(pcbnew.ToMM(v), 6)


def library(lib):
    return os.path.isdir(f"{LIB}/{lib}.pretty")


def load(name):
    lib, fp = name.split(":")
    f = pcbnew.FootprintLoad(f"{LIB}/{lib}.pretty", fp)
    if f is None:
        sys.exit(f"KiCad has no footprint {name}")
    return f


def convert(name):
    f = load(name)
    pads = []
    for p in f.Pads():
        if p.GetShape() not in SHAPES:
            sys.exit(f"{name}: pad {p.GetNumber()} has a shape the engine doesn't support")
        d = p.GetDrillSize()
        pad = {"num": p.GetNumber(), "shape": SHAPES[p.GetShape()], "x": mm(p.GetPosition().x),
               "y": mm(p.GetPosition().y), "w": mm(p.GetSize().x), "h": mm(p.GetSize().y),
               "angle": p.GetOrientationDegrees()}
        if pad["shape"] == "roundrect":
            pad["corner"] = mm(p.GetRoundRectCornerRadius())
        if d.x:
            pad["drill"] = mm(max(d.x, d.y))
        if d.x != d.y:
            pad["slot"] = [mm(d.x), mm(d.y)]
        pads.append(pad)
    marks = []
    for g in f.GraphicalItems():
        if g.GetLayer() == pcbnew.F_SilkS and hasattr(g, "GetShape"):
            if g.GetShape() == pcbnew.SHAPE_T_SEGMENT:
                paths = [[g.GetStart(), g.GetEnd()]]
            elif g.GetShape() == pcbnew.SHAPE_T_POLY:
                s = g.GetPolyShape()
                rings = [s.Outline(i) for i in range(s.OutlineCount())]
                paths = [[r.CPoint(k % r.PointCount()) for k in range(r.PointCount() + 1)] for r in rings]
            else:
                # Arcs and circles by the box around them.
                b = g.GetBoundingBox()
                x0, y0, x1, y1 = b.GetLeft(), b.GetTop(), b.GetRight(), b.GetBottom()
                paths = [[pcbnew.VECTOR2I(*q) for q in ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0))]]
            marks += [{"width": mm(g.GetWidth()), "path": [[mm(q.x), mm(q.y)] for q in w]} for w in paths]
    ends = [q for g in f.GraphicalItems() if g.GetLayer() == pcbnew.F_CrtYd and hasattr(g, "GetStart")
            for q in (g.GetStart(), g.GetEnd())]
    if not ends:
        sys.exit(f"{name}: no courtyard outline")
    xs, ys = [mm(q.x) for q in ends], [mm(q.y) for q in ends]
    return {"pads": pads, "courtyard": [min(xs), min(ys), max(xs), max(ys)], "marks": marks}


if __name__ == "__main__":
    print(json.dumps({n: convert(n) for n in sys.argv[1:]}, indent=1))
