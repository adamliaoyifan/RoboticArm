import os
from pathlib import Path
import subprocess

import pytest


@pytest.mark.parametrize("dt", [.005, .010])
def test_startup_readback_is_stationary_until_first_command(dt):
    python = os.environ.get("NEWTON_PYTHON")
    assets = os.environ.get("NEWTON_ASSETS")
    if not python or not assets:
        pytest.skip("requires Newton interpreter and S20 assets")
    subprocess.run([python, "-I", "-c", """
import sys
from pathlib import Path
sys.path[:0] = [str(Path.cwd() / folder) for folder in
                ("src/luggage_newton", "research/packing_newton/devices")]
from arm import Arm

dt = float(sys.argv[1])
arm = Arm(Path(sys.argv[2]), dt, [2.] * 6)
initial = arm.advance(None)["q"]
for _ in range(4):
    for i in range(round(.01 / dt)):
        state = arm.advance(initial if not i else None)
        assert state["q"] == initial and not any(state["dq"])
command = initial.copy()
command[-1] += 1e-6
assert arm.advance(command)["dq"][-1] > 0
if dt == .005:
    arm.advance(None)
assert arm.advance(initial)["dq"][-1] < 0
""", str(dt), assets], cwd=Path(__file__).resolve().parents[3], check=True)
