"""No obsolete replay command may dispatch to the running graph."""
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.parametrize("args", [[], ["--launch-receipt", "old.json"], ["--help"]])
def test_retired_replay_never_needs_ros(args, tmp_path):
    script = Path(__file__).resolve().parents[3] / "scripts/placement_prior/hardware_place_replay.py"
    result = subprocess.run([sys.executable, "-S", str(script), *args], cwd=tmp_path,
                            capture_output=True, text=True, timeout=5)
    assert result.returncode == 2
    assert result.stderr.startswith("LEGACY_SEGMENTED_ROUTING_RETIRED:")
    assert not result.stdout and not list(tmp_path.iterdir())
