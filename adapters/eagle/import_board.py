"""Reads an EAGLE board (XML, version 6 and later) and writes the engine's
circuit format: board shape, footprints, nets, and the positions of the parts
that must stay where they are. How the original was routed is only measured.

  python3 -I import_board.py BOARD.brd SETTINGS.json CIRCUIT.json

SETTINGS.json holds what an EAGLE file doesn't say; see examples/uno.
"""
import json
import math
import re
import sys
import xml.etree.ElementTree as ET

MIL = 0.0254
TOP, BOTTOM, OUTLINE, PRINT, BODY = "1", "16", "20", "21", "51"


def num(e, k, default=0.0):
    return float(e.get(k, default))


def size(text):
    """A design rule such as 10mil or 0.2mm, in mm."""
    v, unit = re.fullmatch(r"([\d.]+)(mil|mm|in)", text).groups()
    return float(v) * {"mil": MIL, "mm": 1.0, "in": 25.4}[unit]


def turn(e):
    """Mirrored or not, and the angle."""
    m = re.fullmatch(r"S?(M?)R([\d.]+)", e.get("rot", "R0"))
    return bool(m[1]), float(m[2])


def tidy(v):
    return round(v, 4) + 0.0


def line(w):
    """The points of a wire, which may be an arc."""
    a, b = (num(w, "x1"), num(w, "y1")), (num(w, "x2"), num(w, "y2"))
    c = math.radians(num(w, "curve"))
    if abs(c) < 1e-9:
        return [a, b]
    # The centre sits on the middle line, on the left for a positive curve.
    d = 0.5 / math.tan(c / 2)
    m = ((a[0] + b[0]) / 2 - (b[1] - a[1]) * d, (a[1] + b[1]) / 2 + (b[0] - a[0]) * d)
    n = max(2, math.ceil(abs(c) / math.radians(15)))
    out = []
    for k in range(n + 1):
        t = c * k / n
        x, y = a[0] - m[0], a[1] - m[1]
        out.append((m[0] + x * math.cos(t) - y * math.sin(t), m[1] + x * math.sin(t) + y * math.cos(t)))
    return out


def circle(x, y, r, n=24):
    return [(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def pad(q, rules):
    """EAGLE's y points up and ours down, so y changes sign; angles don't."""
    _, rot = turn(q)
    out = {"num": q.get("name"), "x": tidy(num(q, "x")), "y": tidy(-num(q, "y")), "angle": rot}
    if q.tag == "smd":
        w, h, r = num(q, "dx"), num(q, "dy"), num(q, "roundness") / 100
        out.update(w=w, h=h)
        if r >= 1:
            out["shape"] = "circle" if w == h else "oval"
        elif r > 0:
            out.update(shape="roundrect", corner=tidy(r * min(w, h) / 2))
        else:
            out["shape"] = "rect"
        return out
    drill = num(q, "drill")
    ring = min(max(drill * float(rules["rvPadTop"]), size(rules["rlMinPadTop"])), size(rules["rlMaxPadTop"]))
    d = num(q, "diameter") or drill + 2 * ring
    d = max(d, drill + 2 * size(rules["rlMinPadTop"]))
    shape = q.get("shape", "round")
    if shape not in ("round", "octagon", "square", "long"):
        sys.exit(f"can't read pads with the shape {shape}")
    w = d * (1 + float(rules["psElongationLong"]) / 100) if shape == "long" else d
    # An octagon becomes the circle inside it, which gives away a little copper.
    out.update(w=tidy(w), h=tidy(d), drill=drill, shape={"square": "rect", "long": "oval"}.get(shape, "circle"))
    return out


def slots(pads):
    """EAGLE draws a slot as overlapping holes. They become one pad, the
    largest, with a slot in it."""
    out = []
    for q in sorted(pads, key=lambda q: -q["w"]):
        for big in out:
            dx, dy = q["x"] - big["x"], q["y"] - big["y"]
            if q.get("drill") and big.get("drill") and math.hypot(dx, dy) < (q["drill"] + big["drill"]) / 2:
                if min(abs(dx), abs(dy)) > 1e-6 or big["angle"] % 90:
                    sys.exit("can't read a slot that runs at an angle")
                w, h = big.get("slot", [big["drill"]] * 2)
                if round(big["angle"] / 90) % 2:
                    dx, dy = dy, dx
                big["slot"] = [tidy(max(w, 2 * abs(dx) + q["drill"])), tidy(max(h, 2 * abs(dy) + q["drill"]))]
                break
        else:
            out.append(q)
    for q in out:
        q["drill"] = max(q.get("slot", [q.get("drill", 0)]))
    return sorted(out, key=pads.index)


def footprint(p, rules, room):
    pads = slots([pad(q, rules) for q in p if q.tag in ("pad", "smd")])
    if p.findall("hole"):
        sys.exit(f"package {p.get('name')} has holes without copper, which the engine can't place yet")
    marks, seen = [], []
    for q in pads:
        c, s = abs(math.cos(math.radians(q["angle"]))), abs(math.sin(math.radians(q["angle"])))
        w, h = (q["w"] * c + q["h"] * s) / 2, (q["w"] * s + q["h"] * c) / 2
        seen += [(q["x"] - w, q["y"] - h), (q["x"] + w, q["y"] + h)]
    for w in p:
        if w.get("layer") not in (PRINT, BODY) or w.tag not in ("wire", "circle", "rectangle"):
            continue
        if w.tag == "wire":
            pts = line(w)
        elif w.tag == "circle":
            pts = circle(num(w, "x"), num(w, "y"), num(w, "radius"))
            pts.append(pts[0])
        else:
            x0, y0, x1, y1 = (num(w, k) for k in ("x1", "y1", "x2", "y2"))
            pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]
        pts = [(tidy(x), tidy(-y)) for x, y in pts]
        seen += pts
        if w.get("layer") == PRINT:
            marks.append({"width": max(num(w, "width"), 0.1), "path": pts})
    xs, ys = [q[0] for q in seen], [q[1] for q in seen]
    box = [min(xs) - room, min(ys) - room, max(xs) + room, max(ys) + room]
    return {"pads": pads, "courtyard": [tidy(v) for v in box], "marks": marks}


def loop(wires):
    """Joins the wires of an outline into one ring."""
    left = [line(w) for w in wires]
    ring = left.pop(0)
    while left:
        for k, w in enumerate(left):
            for v in (w, w[::-1]):
                if math.dist(v[0], ring[-1]) < 1e-3:
                    ring += v[1:]
                    break
            else:
                continue
            left.pop(k)
            break
        else:
            sys.exit("the outline isn't one closed line")
    if math.dist(ring[0], ring[-1]) > 1e-3:
        sys.exit("the outline isn't closed")
    return ring[:-1]


def clip(f, pose, board):
    """Cuts the part of a fixed part's room that hangs over the board's edge."""
    a = math.radians(pose["rot"])
    c, s = round(math.cos(a)), round(math.sin(a))
    x0, y0, x1, y1 = f["courtyard"]
    # Same turn as the engine: counterclockwise on a screen with y down.
    pts = [(pose["x"] + x * c + y * s, pose["y"] - x * s + y * c) for x, y in ((x0, y0), (x1, y1))]
    lo = [max(min(p[i] for p in pts), board[i] + 0.01) for i in (0, 1)]
    hi = [min(max(p[i] for p in pts), board[i + 2] - 0.01) for i in (0, 1)]
    back = [((x - pose["x"]) * c - (y - pose["y"]) * s, (x - pose["x"]) * s + (y - pose["y"]) * c) for x, y in (lo, hi)]
    xs, ys = sorted(p[0] for p in back), sorted(p[1] for p in back)
    return [tidy(xs[0]), tidy(ys[0]), tidy(xs[1]), tidy(ys[1])]


def convert(path, settings):
    board = ET.parse(path).getroot().find(".//board")
    rules = {q.get("name"): q.get("value") for q in board.find("designrules").findall("param")}
    packages = {(lib.get("name"), p.get("name")): p for lib in board.find("libraries") for p in lib.find("packages")}
    plain = board.find("plain")
    ring = loop([w for w in plain.findall("wire") if w.get("layer") == OUTLINE])
    x0, y1 = min(p[0] for p in ring), max(p[1] for p in ring)
    flip = lambda q: [tidy(q[0] - x0), tidy(y1 - q[1])]
    points = [flip(q) for q in ring]
    box = [0, 0, max(p[0] for p in points), max(p[1] for p in points)]
    holes = [[flip(q) for q in circle(num(h, "x"), num(h, "y"), num(h, "drill") / 2)] for h in plain.findall("hole")]

    footprints, parts = {}, []
    for e in board.find("elements"):
        name, kind = e.get("name"), e.get("package")
        if kind in settings["skip_packages"] or name in settings["skip"]:
            continue
        mirrored, rot = turn(e)
        f = footprint(packages[e.get("library"), kind], rules, settings["room"])
        part = {"ref": name, "value": e.get("value")}
        if name in settings["fixed"]:
            x, y = flip((num(e, "x"), num(e, "y")))
            part["fixed"] = {"x": x, "y": y, "rot": rot, "side": "bottom" if mirrored else "top"}
            f["courtyard"] = clip(f, part["fixed"], box)
        kind = settings["library"] + ":" + re.sub(r"[^\w.-]", "_", kind)
        if footprints.setdefault(kind, f) != f:
            kind += "_" + name
            footprints[kind] = f
        part["footprint"] = kind
        parts.append(part)

    known = {q["ref"] for q in parts}
    widths = {c.get("number"): num(c, "width") for c in board.find("classes")}
    nets, length, vias = [], 0.0, 0
    for s in board.find("signals"):
        pins = [f"{c.get('element')}.{c.get('pad')}" for c in s.findall("contactref") if c.get("element") in known]
        length += sum(math.dist(a, b) for w in s.findall("wire") if w.get("layer") in (TOP, BOTTOM) for a, b in zip(line(w), line(w)[1:]))
        vias += len(s.findall("via"))
        if len(pins) > 1:
            name = s.get("name").replace("/", "_")
            net = {"name": name, "current": settings["current"].get(name, 0.0), "width": tidy(widths[s.get("class", "0")]), "pins": pins}
            for key in ("min_width", "max_length"):
                if name in settings.get(key, {}):
                    net[key] = settings[key][name]
            nets.append(net)
    circuit = {
        "name": settings["name"],
        "layers": [{"name": "F.Cu", "kind": "signal", "gap_below": 1.5}, {"name": "B.Cu", "kind": "signal"}],
        "rules": settings["rules"],
        "outline": {"points": points, "cutouts": holes},
        "footprints": footprints, "parts": parts, "nets": nets,
        "fills": settings["fills"], "near": settings["near"], "blocks": settings["blocks"], "pairs": settings["pairs"],
        "max_distance": settings.get("max_distance", []), "heat": settings.get("heat", []),
    }
    return circuit, {"track_length_mm": round(length, 1), "vias": vias, "parts": len(parts)}


if __name__ == "__main__":
    with open(sys.argv[2]) as fh:
        circuit, original = convert(sys.argv[1], json.load(fh))
    with open(sys.argv[3], "w") as fh:
        json.dump(circuit, fh, indent=1)
    print(json.dumps({"original": original}))
