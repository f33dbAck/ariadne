"""Turns a finished design into a KiCad board.

Run with KiCad's Python:
  /usr/bin/python3 export_board.py DESIGN.json BOARD.kicad_pcb
"""
import json
import math
import sys

import pcbnew
from import_footprints import SHAPES, library, load


def nm(v):
    return pcbnew.FromMM(float(v))


def at(q):
    return pcbnew.VECTOR2I(nm(q[0]), nm(q[1]))


def set_rules(board, r):
    s = board.GetDesignSettings()
    s.m_TrackMinWidth = nm(r["track_width"])
    s.m_MinClearance = nm(r["clearance"])
    s.m_ViasMinSize = nm(r["via_diameter"])
    s.m_MinThroughDrill = nm(r["via_drill"])
    s.m_ViasMinAnnularWidth = nm((r["via_diameter"] - r["via_drill"]) / 2)
    s.m_CopperEdgeClearance = nm(r["edge_clearance"])
    s.m_HoleToHoleMin = nm(r["hole_to_hole"])
    s.m_HoleClearance = nm(r["via_track_clearance"])
    # 7.0 keeps the default net class here; it must not be looser than ours.
    c = s.m_NetSettings.m_DefaultNetClass
    c.SetClearance(nm(r["clearance"]))
    c.SetTrackWidth(nm(r["routed_width"]))
    c.SetViaDiameter(nm(r["via_diameter"]))
    c.SetViaDrill(nm(r["via_drill"]))


def ring(board, pts):
    for a, b in zip(pts, pts[1:] + pts[:1]):
        s = pcbnew.PCB_SHAPE(board)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(at(a))
        s.SetEnd(at(b))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(nm(0.1))
        board.Add(s)


def area(board, pts, layers):
    z = pcbnew.ZONE(board)
    z.Outline().NewOutline()
    for q in pts:
        z.Outline().Append(at(q))
    ls = pcbnew.LSET()
    for la in layers:
        ls.AddLayer(la)
    z.SetLayerSet(ls)
    board.Add(z)
    return z


def line(owner, a, b, layer, width):
    s = pcbnew.FP_SHAPE(owner, pcbnew.SHAPE_T_SEGMENT)
    s.SetStart0(at(a))
    s.SetEnd0(at(b))
    s.SetLayer(layer)
    s.SetWidth(nm(width))
    s.SetDrawCoord()
    owner.Add(s)


def build(board, q):
    """A footprint that KiCad's library lacks, from the circuit's own data."""
    f = pcbnew.FOOTPRINT(board)
    f.Value().SetLayer(pcbnew.F_Fab)
    shapes = {v: k for k, v in SHAPES.items()}
    through = any(d.get("drill") for d in q["pads"])
    f.SetAttributes(pcbnew.FP_THROUGH_HOLE if through else pcbnew.FP_SMD)
    for d in q["pads"]:
        p = pcbnew.PAD(f)
        p.SetNumber(d["num"])
        p.SetShape(shapes[d["shape"]])
        # A new pad is round, and keeps the bridges of a round one otherwise.
        p.SetThermalSpokeAngleDegrees(45 if d["shape"] == "circle" else 90)
        p.SetSize(pcbnew.VECTOR2I(nm(d["w"]), nm(d["h"])))
        if d["shape"] == "roundrect":
            p.SetRoundRectCornerRadius(nm(d["corner"]))
        if d.get("drill"):
            p.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
            p.SetLayerSet(pcbnew.PAD.PTHMask())
            w, h = d.get("slot") or [d["drill"]] * 2
            p.SetDrillShape(pcbnew.PAD_DRILL_SHAPE_CIRCLE if w == h else pcbnew.PAD_DRILL_SHAPE_OBLONG)
            p.SetDrillSize(pcbnew.VECTOR2I(nm(w), nm(h)))
        else:
            p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
            p.SetLayerSet(pcbnew.PAD.SMDMask())
        p.SetPos0(at([d["x"], d["y"]]))
        p.SetPosition(at([d["x"], d["y"]]))
        p.SetOrientationDegrees(d.get("angle", 0))
        f.Add(p)
    for m in q.get("marks", []):
        for a, b in zip(m["path"], m["path"][1:]):
            line(f, a, b, pcbnew.F_SilkS, m["width"])
    x0, y0, x1, y1 = q["courtyard"]
    box = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    for a, b in zip(box, box[1:] + box[:1]):
        line(f, a, b, pcbnew.F_CrtYd, 0.05)
    return f


def export(design, path):
    if design["format"] != "ariadne/1":
        sys.exit("unknown design format")
    circuit = design["circuit"]
    rules, ops = circuit["rules"], design["operations"]
    board = pcbnew.NewBoard(path)
    board.SetCopperLayerCount(len(circuit["layers"]))
    order = [pcbnew.F_Cu] + [pcbnew.In1_Cu + i for i in range(len(circuit["layers"]) - 2)] + [pcbnew.B_Cu]
    layer = {}
    for la, k in zip(circuit["layers"], order):
        board.SetLayerName(k, la["name"])
        layer[la["name"]] = k
    set_rules(board, rules)

    nets, pin_net = {}, {}
    for n in circuit["nets"]:
        nets[n["name"]] = pcbnew.NETINFO_ITEM(board, n["name"])
        board.Add(nets[n["name"]])
        pin_net.update({q: n["name"] for q in n["pins"]})

    outline = circuit["outline"]
    ring(board, outline["points"])
    for c in outline["cutouts"]:
        ring(board, c)

    parts = {q["ref"]: q for q in circuit["parts"]}
    pads = {(name, q["num"]): q for name, f in circuit["footprints"].items() for q in f["pads"]}
    for op in (o for o in ops if o["op"] == "place_part"):
        q = parts[op["ref"]]
        lib, name = q["footprint"].split(":")
        f = load(q["footprint"]) if library(lib) else build(board, circuit["footprints"][q["footprint"]])
        f.SetFPID(pcbnew.LIB_ID(lib, name))
        f.SetReference(q["ref"])
        f.SetValue(q["value"])
        board.Add(f)
        if op["side"] == "bottom":
            f.Flip(pcbnew.VECTOR2I(0, 0), True)
        f.SetOrientationDegrees(f.GetOrientationDegrees() + op["rot"])
        f.SetPosition(at([op["x"], op["y"]]))
        for p in f.Pads():
            net = pin_net.get(f"{q['ref']}.{p.GetNumber()}")
            if net:
                p.SetNet(nets[net])
            # The engine and KiCad must agree on where every pad is.
            d = pads[q["footprint"], p.GetNumber()]
            x, y = (-d["x"] if op["side"] == "bottom" else d["x"]), d["y"]
            s, c = math.sin(math.radians(op["rot"])), math.cos(math.radians(op["rot"]))
            want = at([op["x"] + x * c + y * s, op["y"] - x * s + y * c])
            if (p.GetPosition() - want).EuclideanNorm() > 1000:
                sys.exit(f"{q['ref']}.{p.GetNumber()} is not where the engine put it")

    # Stroke of 15 % of the height, the usual ratio for legible print.
    height = nm(rules["label_height"])
    labels = {o["ref"]: o for o in ops if o["op"] == "place_label"}
    for f in board.GetFootprints():
        text, label = f.Reference(), labels.get(f.GetReference())
        text.SetVisible(label is not None)
        if label:
            back = label["side"] == "bottom"
            text.SetLayer(pcbnew.B_SilkS if back else pcbnew.F_SilkS)
            text.SetMirrored(back)
            text.SetTextSize(pcbnew.VECTOR2I(height, height))
            text.SetTextThickness(round(height * 0.15))
            text.SetKeepUpright(False)
            # KiCad 7 stores the angle relative to the part.
            text.SetTextAngleDegrees(label["rot"] - f.GetOrientationDegrees())
            if abs(text.GetDrawRotation().AsDegrees() - label["rot"]) % 180 > 1e-6:
                sys.exit(f"the label of {f.GetReference()} is turned the wrong way")
            text.SetPosition(at([label["x"], label["y"]]))

    fills = [(o["net"], o["layer"], o.get("region")) for o in ops if o["op"] == "fill_area"]
    fills += [(la["net"], la["name"], None) for la in circuit["layers"] if la["kind"] == "plane"]
    for op in ops:
        if op["op"] == "add_track":
            for a, b in zip(op["path"], op["path"][1:]):
                t = pcbnew.PCB_TRACK(board)
                t.SetStart(at(a))
                t.SetEnd(at(b))
                t.SetWidth(nm(op["width"]))
                t.SetLayer(layer[op["layer"]])
                t.SetNet(nets[op["net"]])
                board.Add(t)
        elif op["op"] == "add_via":
            v = pcbnew.PCB_VIA(board)
            v.SetPosition(at(op["at"]))
            v.SetWidth(nm(rules["via_diameter"]))
            v.SetDrill(nm(rules["via_drill"]))
            v.SetNet(nets[op["net"]])
            board.Add(v)
        elif op["op"] == "block_area":
            z = area(board, op["region"], [layer[n] for n in op["layers"]] or order)
            z.SetIsRuleArea(True)
            z.SetDoNotAllowTracks("copper" in op["blocks"])
            z.SetDoNotAllowCopperPour("copper" in op["blocks"])
            z.SetDoNotAllowVias(bool({"copper", "vias"} & set(op["blocks"])))
            z.SetDoNotAllowFootprints("parts" in op["blocks"])
            z.SetDoNotAllowPads(False)
    for net, name, region in fills:
        z = area(board, region or outline["points"], [layer[name]])
        # A filled layer makes way for an area with a purpose of its own.
        z.SetPriority(1 if region else 0) if hasattr(z, "SetPriority") else z.SetAssignedPriority(1 if region else 0)
        z.SetNet(nets[net])
        z.SetLocalClearance(nm(rules["fill_clearance"]))
        z.SetMinThickness(nm(rules["fill_min_width"]))
        # Thin spokes on through-hole pads, so that they can be soldered.
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THT_THERMAL)
        z.SetThermalReliefGap(nm(rules["fill_clearance"]))
        z.SetThermalReliefSpokeWidth(nm(max(0.3, rules["fill_min_width"])))
    board.BuildConnectivity()
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(path, board)


if __name__ == "__main__":
    with open(sys.argv[1]) as fh:
        export(json.load(fh), sys.argv[2])
