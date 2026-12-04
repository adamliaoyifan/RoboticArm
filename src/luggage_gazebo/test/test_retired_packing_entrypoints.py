"""Retired public commands reject without importing ROS or starting effects."""
import os
from pathlib import Path
import subprocess
import sys
import pytest


@pytest.mark.parametrize('name',[
    'place_smoke_driver.py','motion_occ_eval_driver.py','pack_eval_driver.py',
    'cargo_map_integrate_eval_driver.py','m3_three_box_driver.py','place_only_eval_driver.py'])
def test_old_driver_rejects_without_site_packages(name):
    if os.environ.get('G_INGRESS_TEST_MODE')=='installed':
        from ament_index_python.packages import get_package_prefix
        path=Path(get_package_prefix('luggage_gazebo'))/'lib/luggage_gazebo'/name
    else:
        path=Path(__file__).resolve().parents[1]/'scripts'/name
    # -S removes ROS/site packages: reaching ROS initialization would fail with
    # an import error, not the explicit retirement result.
    result=subprocess.run([sys.executable,'-S',str(path)],capture_output=True,text=True,timeout=5)
    assert result.returncode==2
    assert result.stdout==''
    assert result.stderr.startswith('LEGACY_SEGMENTED_ROUTING_RETIRED:')
