"""Retired public CLI calls refuse before loading ROS, even with old flags."""
import os
from pathlib import Path
import subprocess
import sys

import pytest


ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("tool", ["todo3_pick_driver.py", "select_place_path_probe.py"])
@pytest.mark.parametrize("arguments", [[], ["--v2"]], ids=["no_args", "v2"])
def test_retired_cli_refuses_without_loading_ros(tmp_path, tool, arguments):
    marker = tmp_path / "ros_import_attempted"
    (tmp_path / "rclpy.py").write_text(
        "from pathlib import Path\n"
        f"Path({str(marker)!r}).write_text('attempted')\n"
        "raise RuntimeError('retired tool imported ROS')\n"
    )
    environment = dict(os.environ, PYTHONPATH=str(tmp_path))
    result = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / tool), *arguments],
        cwd=tmp_path, env=environment, capture_output=True, text=True, timeout=5,
    )
    assert result.returncode == 2, result.stderr
    assert "RETIRED_V1_WIRE_TOOL" in result.stderr
    assert tool in result.stderr
    assert "src/luggage_planning/README.md" in result.stderr
    assert result.stdout == ""
    assert not marker.exists(), "retired CLI attempted to import ROS"
    assert sorted(p.name for p in tmp_path.iterdir()) == ["rclpy.py"]
