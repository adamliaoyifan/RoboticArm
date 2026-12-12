"""Exercise the real rehearsal allowlist and the one-shot preflight without ROS startup."""
import json
from pathlib import Path
import subprocess
import sys

import pytest
from ament_index_python.packages import get_package_share_directory

from ranker_release_fixture import release_files
from test_simulation import module


def test_rehearsal_allowlist_and_simulation_arguments(tmp_path):
    scene = Path(get_package_share_directory('luggage_description')) / 'config/scene_tf_deploy_update.yaml'
    weights = release_files(tmp_path / 'weights', str(scene))
    from test_rehearsal import workspace
    command = workspace(tmp_path, [{'ready': True}])
    (tmp_path / 'profile.yaml').write_text('operation_search_mode: canonical\n')
    flags = ['--position-ranker', 'hybrid', '--policy-weights', weights]
    result = subprocess.run(command + flags, capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stdout + result.stderr
    [attempt] = json.loads((tmp_path / 'calls.json').read_text())
    assert attempt[-4:] == flags and '--start' not in attempt
    frozen = json.loads((tmp_path / 'evidence/identity.json').read_text())
    assert weights in frozen and str(Path(weights).with_name('model.json')) in frozen
    runner = module('simulation')
    native = runner.simulation_launch_command('/profile', '/run', '/deps', 'observer')
    ranked = runner.simulation_launch_command('/profile', '/run', '/deps', 'observer',
                                              position_ranker='hybrid', policy_weights=weights)
    assert ranked == native + ['operation_position_ranker:=hybrid', 'operation_policy_weights:=' + weights]


@pytest.mark.parametrize('flags,reason', [
    (['--position-ranker', 'learned'], 'ABSOLUTE_MODEL'),
    (['--policy-weights', '/invalid/model.safetensors'], 'NATIVE_FORBIDS'),
    (['--position-ranker', 'hybrid', '--policy-weights', '/missing/model.safetensors'], 'POLICY_RELEASE_REQUIRED'),
])
def test_one_shot_rejects_model_before_discovery(tmp_path, flags, reason):
    profile = tmp_path / 'profile.yaml'
    profile.write_text('runtime:\n  operation_search_mode: batched\n')
    command = [sys.executable, str(Path(__file__).with_name('simulation.py')),
               '--evidence', str(tmp_path / 'run'), '--semantic-deps', str(tmp_path / 'deps'),
               '--build-receipt', str(tmp_path / 'build.json'), '--profile-config', str(profile)]
    result = subprocess.run(command + flags, capture_output=True, text=True, timeout=10)
    assert result.returncode == 2 and reason in result.stdout
    receipt = json.loads((tmp_path / 'run/manifest.json').read_text())
    assert receipt['outcome'] == 'POSITION_RANKER_REFUSED' and receipt['nodes_started'] == 0


def test_active_position_log_survives_campaign_poll(tmp_path, monkeypatch):
    from luggage_planning.joint_operation.collection_diagnostics import CollectionDiagnostics
    from runtime_metrics import CampaignStorage
    runner = module('simulation')
    run = tmp_path/'live'
    run.mkdir()
    storage = CampaignStorage(run)
    with pytest.raises(ValueError, match='CAMPAIGN_SIBLING'):
        runner.decision_destination(run, str(tmp_path/'new-log'), '', False)
    with pytest.raises(ValueError, match='AMBIGUOUS'):
        runner.decision_destination(run, '', 'collection', True)
    root = runner.decision_destination(run, '', '', True)
    monkeypatch.delenv('ELFIN_PLACEMENT_COLLECTION', raising=False)
    monkeypatch.setenv('ELFIN_POSITION_DECISIONS', str(root))
    sink = CollectionDiagnostics('interrupted')
    try:
        sink.emit('decision_dispatch', batch_index=1)
        record = (sink.folder/'events.jsonl').read_text()
        assert json.loads(record)['event_type'] == 'decision_dispatch'
        assert storage.sample()[0] >= len(record)
        assert not (sink.folder/'health.json').exists()
    finally:
        sink.close()
    assert json.loads((sink.folder/'health.json').read_text())['complete']
