"""The engine's estimate of a frequency shift against a circuit simulation.
Needs ngspice."""
import json
import pathlib
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).parent.parent
sys.path.insert(0, str(ROOT / "adapters/ngspice"))
import simulate as sim  # noqa: E402

MODEL = sim.Model(ROOT / "examples/filter.cir")


def test_model_matches_the_design_formulas():
    # 1 MHz and Q 2, less what the op amp's limited speed takes away.
    [(f, q)] = sim.simulate([(MODEL.nominal, [])], MODEL)
    assert 0.95e6 < f < 1e6 and q == pytest.approx(2, rel=0.05)


def test_couplings_predict_the_simulated_shift(tmp_path):
    circuit = ROOT / "examples/filter_2layer.json"
    out = tmp_path / "d.json"
    subprocess.run([sim.ENGINE, "solve", circuit, "-o", out], check=True)
    stray = sim.stray_of(out)
    weight = {frozenset(c["nets"]): c["per_pf"] for c in json.loads(circuit.read_text())["couplings"]}
    predicted = sum(weight.get(frozenset((a, b)), 0) * c for a, b, c in stray)
    (f0, _), (f, _) = sim.simulate([(MODEL.nominal, []), (MODEL.nominal, stray)], MODEL)
    assert predicted < -0.01
    assert 100 * (f / f0 - 1) == pytest.approx(predicted, rel=0.03)
