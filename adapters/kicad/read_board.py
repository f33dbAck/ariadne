"""Runs KiCad's rule check on a saved board and lists its copper shapes.

Run with KiCad's Python:
  /usr/bin/python3 read_board.py BOARD.kicad_pcb REPORT.txt COPPER.json
"""
import json
import sys

import pcbnew


def rings(poly):
    out = []
    for i in range(poly.OutlineCount()):
        o = poly.Outline(i)
        out.append([[pcbnew.ToMM(o.CPoint(k).x), pcbnew.ToMM(o.CPoint(k).y)] for k in range(o.PointCount())])
    return out


def copper(board):
    """One entry per conductor: its pin, if any, and its shape on each layer.
    A shape is a list of polygons, or a line with a width."""
    out = []
    layers = list(board.GetEnabledLayers().CuStack())
    for f in board.GetFootprints():
        for p in f.Pads():
            shapes = {}
            for la in layers:
                if p.IsOnLayer(la):
                    s = pcbnew.SHAPE_POLY_SET()
                    p.TransformShapeToPolygon(s, la, 0, 1000)
                    shapes[la] = {"polygons": rings(s)}
            out.append({"pin": f"{f.GetReference()}.{p.GetNumber()}", "layers": shapes})
    for t in board.GetTracks():
        a, b = t.GetStart(), t.GetEnd()
        line = [[pcbnew.ToMM(a.x), pcbnew.ToMM(a.y)], [pcbnew.ToMM(b.x), pcbnew.ToMM(b.y)]]
        shape = {"line": line, "width": pcbnew.ToMM(t.GetWidth())}
        out.append({"pin": None, "layers": {la: shape for la in layers if t.IsOnLayer(la)}})
    for z in board.Zones():
        if not z.GetIsRuleArea():
            for la in z.GetLayerSet().CuStack():
                # Every separate island is its own conductor.
                out += [{"pin": None, "layers": {la: {"polygons": [r]}}} for r in rings(z.GetFilledPolysList(la))]
    return out


if __name__ == "__main__":
    board = pcbnew.LoadBoard(sys.argv[1])
    if not pcbnew.WriteDRCReport(board, sys.argv[2], pcbnew.EDA_UNITS_MILLIMETRES, True):
        sys.exit("KiCad could not run its rule check")
    with open(sys.argv[3], "w") as fh:
        json.dump(copper(board), fh)
