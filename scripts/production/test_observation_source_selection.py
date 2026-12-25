"""Observation-source selection remains available when auditing archived captures."""
import pytest
from capture_contract import evaluate
from luggage_sim_runtime.operation_launch import operation_o_sources
import simulation


@pytest.mark.parametrize('selection', [None, 'rgbd', 'lidar', 'rgbd_lidar'])
def test_preserves_profile_or_forwards_exact_override(tmp_path, selection):
    profile = tmp_path/'profile.yaml'
    profile.write_text("runtime: {operation_o_sources: lidar}\n")
    result = evaluate(profile, observation_sources=selection, map_initialization='observed-only', start=False)
    assert result['selected_sources'] == (selection or 'lidar')
    assert not result['map_consumer_enabled']


@pytest.mark.parametrize('selection', ['unknown', 'disabled', '', False])
def test_invalid_source_choice_refuses_before_launch(selection):
    with pytest.raises(ValueError, match='UNSUPPORTED_OPERATION_O_SOURCES'):
        operation_o_sources(dict(operation_o_sources=selection))


def test_cli_invalid_selection_never_creates_run_directory(tmp_path):
    output = tmp_path/'not_created'
    with pytest.raises(SystemExit) as stopped:
        simulation.main(['--evidence', str(output), '--newton-assets', '/assets',
                         '--build-receipt', '/build', '--observation-sources', 'unknown'])
    assert stopped.value.code == 2 and not output.exists()
