"""Actual preflight and simulation CLI boundaries, without starting a stack."""
import json
from pathlib import Path
import subprocess
import sys

import pytest

TOOLS = Path(__file__).parent


@pytest.mark.parametrize('selection,override,mode,start,passed,compatible', [
    ('rgbd_lidar', None, 'declared-empty', True, False, False),
    ('rgbd', 'lidar', 'declared-empty', True, False, False),
    ('rgbd_lidar', None, 'observed-only', True, True, True),
    ('lidar', None, 'verified-empty', True, True, True),
    ('rgbd_lidar', 'rgbd', 'declared-empty', True, True, True),
    ('rgbd_lidar', None, 'declared-empty', False, True, False),
])
def test_actual_contract_cli(tmp_path, selection, override, mode, start, passed, compatible):
    profile = tmp_path/'profile.yaml'
    profile.write_text('runtime:\n  operation_o_sources: '+selection+'\n')
    source, output = tmp_path/'input.json', tmp_path/'result.json'
    source.write_text(json.dumps(dict(profile=str(profile), observation_sources=override,
        map_initialization=mode, start=start)))
    result = subprocess.run([sys.executable, str(TOOLS/'capture_contract.py'),
        '--input', str(source), '--output', str(output)], capture_output=True, text=True)
    receipt = json.loads(output.read_text())
    assert result.returncode == (0 if passed else 2)
    assert receipt['verdict'] == ('PASS' if passed else 'FAIL')
    assert receipt['prospective_product_compatible'] is compatible
    assert receipt['selected_sources'] == (override or selection)
    assert receipt['map_consumer_enabled'] is start
    assert receipt['reasons'] == ([] if passed else ['LIDAR_EVIDENCE_REQUIRES_OBSERVED_OR_VERIFIED_MAP'])
