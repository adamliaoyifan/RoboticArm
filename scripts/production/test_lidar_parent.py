"""The production parent consumes the real evidence CLI, including refusal."""
import json

import pytest

import simulation
from test_lidar_evidence import fixture


@pytest.mark.parametrize('damage,complete', [
    ('healthy', True), ('missing_raw', False),
    ('wrong_frame', False), ('missing_page', False),
])
def test_parent_requires_measured_lidar_chain(tmp_path, damage, complete):
    run = tmp_path/'run'
    fixture(run, damage)
    manifest = dict(capture_complete=True, missing=[])
    simulation.finish_lidar_evidence(run, manifest)
    report = json.loads((run/'lidar_evidence.json').read_text())
    assert manifest['capture_complete'] is complete
    assert report['complete'] is complete
    assert bool(manifest['missing']) is not complete
    assert (run/'lidar_evidence.log').exists()


def test_missing_run_cannot_pass_parent(tmp_path):
    manifest = dict(capture_complete=True, missing=[])
    simulation.finish_lidar_evidence(tmp_path, manifest)
    assert manifest['capture_complete'] is False
    assert manifest['missing']
