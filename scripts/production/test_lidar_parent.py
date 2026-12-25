"""Replay the archived LiDAR evidence CLI including refusal."""
import json

import pytest

from pathlib import Path
import subprocess
import sys
from test_lidar_evidence import fixture


@pytest.mark.parametrize('damage,complete', [
    ('healthy', True), ('missing_raw', False),
    ('wrong_frame', False), ('missing_page', False),
])
def test_parent_requires_measured_lidar_chain(tmp_path, damage, complete):
    run = tmp_path/'run'
    fixture(run, damage)
    result, report = audit(run, tmp_path/'verdict.json')
    assert report['complete'] is complete
    assert (result.returncode == 0) is complete
    assert json.loads(result.stdout)['verdict'] == report['verdict']


def audit(folder, output):
    command = [sys.executable, str(Path(__file__).with_name('lidar_evidence.py')),
               '--run', str(folder), '--output', str(output)]
    result = subprocess.run(command, capture_output=True, text=True, timeout=30)
    return result, json.loads(output.read_text())


def test_missing_run_cannot_pass_parent(tmp_path):
    result, report = audit(tmp_path/'missing', tmp_path/'verdict.json')
    assert result.returncode == 1 and not report['complete'] and report['reasons']
