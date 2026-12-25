"""Exercise ranker selection and position journals without ROS startup."""
import json
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory

from ranker_release_fixture import release_files
from luggage_planning.deploy.ranker_launch import simulation_ranker
import simulation


def test_simulation_ranker_pins_weights_and_manifest(tmp_path):
    scene = Path(get_package_share_directory('luggage_description')) / 'config/scene_tf_deploy_update.yaml'
    weights = release_files(tmp_path / 'weights', str(scene))
    profile = tmp_path/'profile.yaml'
    profile.write_text('operation_search_mode: canonical\n')
    selection = simulation_ranker(profile, 'hybrid', weights)
    assert selection.policy_weights == weights and selection.position_ranker == 'hybrid'
    assert len(selection.weights_sha256) == len(selection.manifest_sha256) == 64


@pytest.mark.parametrize('flags,reason', [
    (['--position-ranker', 'learned'], 'ABSOLUTE_MODEL'),
    (['--policy-weights', '/invalid/model.safetensors'], 'NATIVE_FORBIDS'),
    (['--position-ranker', 'hybrid', '--policy-weights', '/missing/model.safetensors'], 'POLICY_RELEASE_REQUIRED'),
])
def test_one_shot_rejects_model_before_discovery(tmp_path, flags, reason):
    profile = tmp_path / 'profile.yaml'
    profile.write_text('runtime:\n  operation_search_mode: batched\n')
    options = dict(zip(flags[::2], flags[1::2]))
    with pytest.raises(ValueError, match=reason):
        simulation_ranker(profile, options.get('--position-ranker'), options.get('--policy-weights'))
    assert not (tmp_path/'run').exists()


def test_active_position_log_survives_campaign_poll(tmp_path, monkeypatch):
    from luggage_planning.joint_operation.collection_diagnostics import CollectionDiagnostics
    from runtime_metrics import CampaignStorage
    run = tmp_path/'live'
    run.mkdir()
    storage = CampaignStorage(run)
    with pytest.raises(ValueError, match='CAMPAIGN_SIBLING'):
        simulation.decision_destination(run, str(tmp_path/'new-log'), '', False)
    with pytest.raises(ValueError, match='AMBIGUOUS'):
        simulation.decision_destination(run, '', 'collection', True)
    root = simulation.decision_destination(run, '', '', True)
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
