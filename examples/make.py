"""Writes the example circuits. Footprints come from KiCad, so run it with
KiCad's Python:  /usr/bin/python3 examples/make.py"""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).parent
sys.path.insert(0, str(HERE.parent / "adapters/kicad"))
from import_footprints import convert  # noqa: E402

R = "Resistor_SMD:R_0603_1608Metric"
C = "Capacitor_SMD:C_0603_1608Metric"
C_BIG = "Capacitor_SMD:C_0805_2012Metric"
LED = "LED_SMD:LED_0603_1608Metric"
SOT = "Package_TO_SOT_SMD:SOT-23-5"
PINS = "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical"

TWO = [{"name": "F.Cu", "kind": "signal", "gap_below": 1.51}, {"name": "B.Cu", "kind": "signal"}]
FOUR = [
    {"name": "F.Cu", "kind": "signal", "gap_below": 0.21},
    {"name": "In1.Cu", "kind": "plane", "net": "GND", "gap_below": 1.065},
    {"name": "In2.Cu", "kind": "plane", "net": "VCC", "gap_below": 0.21},
    {"name": "B.Cu", "kind": "signal"},
]


def write(name, w, h, layers, parts, nets, near=(), fills=()):
    data = {
        "name": name,
        "layers": layers,
        "outline": {"points": [[0, 0], [w, 0], [w, h], [0, h]]},
        "parts": [dict(ref=r, footprint=f, value=v, **({"edge": x[0]} if x else {})) for r, f, v, *x in parts],
        "nets": [dict(name=n, current=i, pins=p.split()) for n, i, p in nets],
        "near": [list(q) for q in near],
        "fills": [dict(net=n, layer=la) for n, la in fills],
        "footprints": {f: convert(f) for f in sorted({q[1] for q in parts})},
    }
    # adapters/ngspice/simulate.py adds the couplings. Keep them.
    out = HERE / f"{name}.json"
    if out.exists() and (c := json.loads(out.read_text()).get("couplings")):
        data["couplings"] = c
    out.write_text(json.dumps(data, indent=1) + "\n")


# Two LEDs with their resistors on a 5 V supply.
write("tiny", 20, 15, TWO,
      parts=[("J1", PINS, "5V", "left"), ("R1", R, "1k"), ("R2", R, "1k"), ("D1", LED, "red"), ("D2", LED, "green")],
      nets=[("VCC", 0.01, "J1.1 R1.1 R2.1"), ("GND", 0.01, "J1.2 D1.1 D2.1"), ("LED1", 0.005, "R1.2 D1.2"), ("LED2", 0.005, "R2.2 D2.2")])

# 1 MHz multiple-feedback band-pass filter: gain 1, Q 2, 100 pF capacitors.
#   R1 = Q/(2 pi f C)   R2 = Q/(2 pi f C (2Q^2 - 1))   R3 = Q/(pi f C)
# OPA354 pins (SOT-23-5): 1 out, 2 V-, 3 +in, 4 -in, 5 V+.
W, H = 40, 30
filter_parts = [
    ("J1", PINS, "5V", "top"),
    ("J2", PINS, "IN", "left"),
    ("J3", PINS, "OUT", "right"),
    ("U1", SOT, "OPA354"),
    ("R1", R, "3.16k"), ("R2", R, "453"), ("R3", R, "6.34k"),
    ("C1", C, "100p C0G"), ("C2", C, "100p C0G"),
    ("R4", R, "10k"), ("R5", R, "10k"), ("C3", C, "1u"),   # half-supply reference
    ("C4", C, "100n"), ("C5", C_BIG, "10u"),               # supply decoupling
    ("C6", C, "100n"), ("C7", C, "100n"), ("R6", R, "49.9"),  # input and output coupling
]
filter_nets = [
    ("VCC", 0.05, "J1.1 U1.5 R4.1 C4.1 C5.1"),
    ("GND", 0.05, "J1.2 J2.2 J3.2 U1.2 R5.2 C3.2 C4.2 C5.2"),
    ("VREF", 0.001, "R4.2 R5.1 C3.1 R2.2 U1.3"),
    ("IN", 0.001, "J2.1 C6.1"),
    ("IN_AC", 0.001, "C6.2 R1.1"),
    ("MID", 0.001, "R1.2 R2.1 C1.1 C2.1"),
    ("INV", 0.001, "C2.2 R3.1 U1.4"),
    ("AMP", 0.02, "U1.1 C1.2 R3.2 R6.1"),
    ("OUT_R", 0.02, "R6.2 C7.1"),
    ("OUT", 0.02, "C7.2 J3.1"),
]
near = [("C4.1", "U1.5"), ("C3.1", "U1.3")]
write("filter_2layer", W, H, TWO, filter_parts, filter_nets, near, fills=[("GND", "B.Cu")])
write("filter_4layer", W, H, FOUR, filter_parts, filter_nets, near)
