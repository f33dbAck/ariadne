"""Simulates a filter with the stray capacitance of its layout. Needs ngspice.

  python3 simulate.py layout MODEL.cir DESIGN.json [DESIGN.json ...]
      How far each layout shifts the centre frequency, and how much the result
      spreads when parts, temperature, supply and board material vary.
  python3 simulate.py weights MODEL.cir CIRCUIT.json
      Adds to the circuit how much each net pair's stray capacitance shifts the
      frequency (% per pF), so that the engine can avoid the harmful ones.
"""
import json
import math
import pathlib
import random
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from itertools import combinations

ENGINE = pathlib.Path(__file__).resolve().parents[2] / "target/release/pcb-engine"
RUNS = 300
TEMPERATURES = (-20.0, 70.0)
# Board material and thickness move all stray capacitance together.
BOARD_SPREAD = 0.15
OUTPUT = "OUT"


class Model:
    def __init__(self, path):
        self.text = pathlib.Path(path).read_text()
        self.vary = {m[1]: (float(m[2]), float(m[3]), float(m[4]), m[5])
                     for m in re.finditer(r"^\*vary (\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)", self.text, re.M)}
        self.nominal = {k: v[0] for k, v in self.vary.items()}

    def netlist(self, values, stray):
        params = "\n".join(f".param {k}={v!r}" for k, v in values.items())
        node = lambda n: "0" if n == "GND" else n  # noqa: E731
        caps = "\n".join(f"Cstray{i} {node(a)} {node(b)} {c}p" for i, (a, b, c) in enumerate(stray))
        return f"stray\n{params}\n{self.text}\n{caps}\n"


def simulate(cases, model):
    """Centre frequency (Hz) and Q for each (values, stray), from the two
    frequencies where the output is 3 dB below its peak."""
    def one(case):
        with tempfile.TemporaryDirectory() as d:
            f = pathlib.Path(d) / "a.cir"
            f.write_text(model.netlist(*case) + ".options reltol=1e-6\n.control\nset wr_singlescale\nset numdgt=12\n"
                         f"ac dec 800 200k 5meg\nwrdata {d}/out.data vm({OUTPUT})\nquit\n.endc\n.end\n")
            p = subprocess.run(["ngspice", "-b", str(f)], capture_output=True, text=True)
            out = pathlib.Path(d) / "out.data"
            if not out.exists():
                raise RuntimeError(f"ngspice failed: {(p.stdout + p.stderr)[-600:]}")
            pts = [tuple(map(float, ln.split()[:2])) for ln in out.read_text().splitlines()]
        return centre(pts)
    with ThreadPoolExecutor(4) as pool:
        return list(pool.map(one, cases))


def centre(pts):
    k = max(range(len(pts)), key=lambda i: pts[i][1])
    if not 1 < k < len(pts) - 2:
        raise RuntimeError("no peak inside the simulated range")
    # Fit a parabola through the peak, on a logarithmic frequency axis.
    (_, a), (_, b), (_, c) = pts[k - 1:k + 2]
    peak = b + (a - c) ** 2 / (8 * (2 * b - a - c))
    level = peak / math.sqrt(2)

    def crossing(rng):
        for i in rng:
            (f0, v0), (f1, v1) = pts[i], pts[i + 1]
            if (v0 - level) * (v1 - level) <= 0:
                return math.exp(math.log(f0) + (level - v0) / (v1 - v0) * math.log(f1 / f0))
        raise RuntimeError("the simulated range is too narrow")
    lo, hi = crossing(range(k - 1, -1, -1)), crossing(range(k, len(pts) - 1))
    return math.sqrt(lo * hi), math.sqrt(lo * hi) / (hi - lo)


def stray_of(design, step="0.1"):
    out = subprocess.run([ENGINE, "stray", design, step], capture_output=True, text=True, check=True).stdout
    return [(*q["nets"], q["pf"]) for q in json.loads(out)]


def spread(values):
    m = sum(values) / len(values)
    return 100 * math.sqrt(sum((v - m) ** 2 for v in values) / (len(values) - 1)) / m


def samples(model, seed=1):
    """The same random units for every layout, so differences are the layout's."""
    rng = random.Random(seed)
    out = []
    for _ in range(RUNS):
        dt = rng.uniform(*TEMPERATURES) - 25
        parts = {k: v * max(0.1, 1 + rng.gauss(0, tol / 3)) * (1 + tc * dt) for k, (v, tol, tc, _) in model.vary.items()}
        out.append((parts, 1 + rng.gauss(0, BOARD_SPREAD / 3)))
    return out


def layouts(model_file, designs):
    model = Model(model_file)
    units = samples(model)
    f_ideal, q_ideal = simulate([(model.nominal, [])], model)[0]
    ideal = simulate([(p, []) for p, _ in units], model)
    rows = [{"layout": "ideal wiring", "f_khz": f_ideal / 1e3, "shift_pct": 0.0, "q": q_ideal,
             "spread_parts_pct": spread([f for f, _ in ideal]), "spread_board_pct": 0.0}]
    for d in designs:
        s = stray_of(d)
        scaled = lambda k: [(a, b, c * k) for a, b, c in s]  # noqa: E731
        f, q = simulate([(model.nominal, s)], model)[0]
        both = simulate([(p, scaled(k)) for p, k in units], model)
        board = simulate([(model.nominal, scaled(k)) for _, k in units], model)
        rows.append({"layout": pathlib.Path(d).stem, "f_khz": f / 1e3, "shift_pct": 100 * (f / f_ideal - 1), "q": q,
                     "spread_parts_pct": spread([x for x, _ in both]), "spread_board_pct": spread([x for x, _ in board])})
    return rows


def weights(model_file, circuit_file, dc=0.2):
    model = Model(model_file)
    circuit = json.loads(pathlib.Path(circuit_file).read_text())
    pairs = list(combinations([n["name"] for n in circuit["nets"]], 2))
    base, *moved = simulate([(model.nominal, [])] + [(model.nominal, [(a, b, dc)]) for a, b in pairs], model)
    # Effects below 0.001 % per pF are numerical noise.
    circuit["couplings"] = [{"nets": list(p), "per_pf": round(w, 5)} for p, (f, _) in zip(pairs, moved)
                            if abs(w := 100 * (f / base[0] - 1) / dc) > 1e-3]
    pathlib.Path(circuit_file).write_text(json.dumps(circuit, indent=1) + "\n")
    return circuit["couplings"]


if __name__ == "__main__":
    if len(sys.argv) < 4 or sys.argv[1] not in ("layout", "weights"):
        sys.exit(__doc__)
    if sys.argv[1] == "weights":
        for w in sorted(weights(*sys.argv[2:4]), key=lambda w: w["per_pf"]):
            print(f"{'-'.join(w['nets']):16} {w['per_pf']:+.4f} % per pF")
    else:
        for r in layouts(sys.argv[2], sys.argv[3:]):
            print("  ".join(f"{k} {v:.4f}" if isinstance(v, float) else f"{v:24}" for k, v in r.items()))
