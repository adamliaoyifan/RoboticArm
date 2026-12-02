"""Original native exploration provenance; no planner or simulator is started."""
import json
from pathlib import Path
import subprocess
import sys

import pytest

from connection_exploration_inputs import freeze_exploration
from connection_replay_inputs import boundary_bytes, digest
from test_connection_replay_inputs import boundary


def exploration_run(root, *, attached=False):
    from luggage_msgs.action import ExecuteJointOperationV2
    from luggage_msgs.srv import PlanSnapshotJointPathV2 as Service
    from moveit_msgs.msg import PlanningScene, AttachedCollisionObject
    from rclpy.serialization import serialize_message

    runtime = root/'runtime'
    folder = runtime/'execution'/'original-operation'
    folder.mkdir(parents=True)
    urdf = b'<robot name="fixture"/>'
    (runtime/'robot.urdf').write_bytes(urdf)
    (runtime/'robot.srdf').write_bytes(urdf)
    goal = ExecuteJointOperationV2.Goal(budget_s=1200.)
    goal.plan.request_id = 'original-preparation'
    goal.plan.model_sha256 = digest(urdf + urdf)
    scene = PlanningScene()
    if attached:
        scene.robot_state.attached_collision_objects = [AttachedCollisionObject()]
    scene_raw = serialize_message(scene)
    query = Service.Request(request_id=goal.plan.request_id + ':explore:probe-1',
        snapshot_id='original-snapshot', model_sha256=goal.plan.model_sha256,
        scene_sha256=digest(scene_raw), scene_cdr=scene_raw,
        start_joints=[0.]*6, goal_joints=[.1]*6, budget_s=5.)
    response = Service.Response(request_id=query.request_id, snapshot_id=query.snapshot_id,
        model_sha256=query.model_sha256, scene_sha256=query.scene_sha256,
        success=False, complete=False, reason='DEADLINE')
    rows = [boundary(folder, name, serialize_message(value)) for name, value in (
        ('00000_execute_goal.gz', goal), ('00001_explore_connection_request.gz', query),
        ('00002_explore_connection_response.gz', response))]
    (folder/'manifest.json').write_text(json.dumps(dict(records=rows)))
    (root/'manifest.json').write_text(json.dumps(dict(finished_at='2026-11-30T07:00:00+08:00',
        capture_complete=True, missing=[], residuals_after=[])))
    return folder, rows


def test_actual_query_bytes_and_call_budget_are_preserved(tmp_path):
    folder, rows = exploration_run(tmp_path)
    call = freeze_exploration(tmp_path)['calls'][0]
    assert call['category'] == 'unloaded_postplace'
    assert call['raw'] == boundary_bytes(folder, rows[1])
    assert call['response_raw'] == boundary_bytes(folder, rows[2])
    assert call['request'].request_id == 'original-preparation:explore:probe-1'
    assert call['owner_budget_s'] == 5.
    assert call['derivation']['original_execution_budget_s'] == 1200.
    assert call['derivation']['query_synthesized'] is False
    assert call['owner_request_id'] == freeze_exploration(tmp_path)['calls'][0]['owner_request_id']


@pytest.mark.parametrize('change', ['active', 'missing', 'residual', 'absent_residual'])
def test_open_or_incomplete_capture_is_refused(tmp_path, change):
    exploration_run(tmp_path)
    path = tmp_path/'manifest.json'
    data = json.loads(path.read_text())
    if change == 'active':
        data.pop('finished_at')
    elif change == 'missing':
        data['missing'] = ['raw input']
    elif change == 'residual':
        data['residuals_after'] = ['owned stack']
    else:
        data.pop('residuals_after')
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='CLOSED_COMPLETE_EXPLORATION_CAPTURE_REQUIRED'):
        freeze_exploration(tmp_path)


def test_loaded_scene_is_not_reclassified_as_postrelease(tmp_path):
    exploration_run(tmp_path, attached=True)
    with pytest.raises(ValueError, match='FULL_UNLOADED_EXPLORATION_SCENE_REQUIRED'):
        freeze_exploration(tmp_path)


def test_missing_response_and_corrupt_payload_do_not_get_defaults(tmp_path):
    folder, rows = exploration_run(tmp_path)
    path = folder/'manifest.json'
    path.write_text(json.dumps(dict(records=rows[:-1])))
    with pytest.raises(ValueError, match='UNPAIRED_ORIGINAL_EXPLORATION_RPC'):
        freeze_exploration(tmp_path)
    path.write_text(json.dumps(dict(records=rows)))
    (folder/rows[1]['file']).write_bytes(b'corrupt')
    with pytest.raises(ValueError, match='STORED_BOUNDARY_HASH_MISMATCH'):
        freeze_exploration(tmp_path)


def test_official_freezer_cli_preserves_original_failure_and_rejects_corruption(tmp_path):
    run = tmp_path/'source'
    folder, rows = exploration_run(run)
    script = Path(__file__).with_name('connection_replay_inputs.py')
    def invoke(name):
        output = tmp_path/name
        result = subprocess.run([sys.executable, str(script), '--exploration-runs', str(run),
            '--evidence', str(output)], capture_output=True, text=True)
        return result, json.loads((output/'manifest.json').read_text())
    result, report = invoke('healthy')
    assert result.returncode == 0, result.stderr
    assert report['capture_complete'] and not report['workload_complete']
    assert report['selected'][0]['original_reason'] == 'DEADLINE'
    assert report['selected'][0]['owner_budget_s'] == 5.
    (folder/rows[1]['file']).write_bytes(b'corrupt')
    result, report = invoke('corrupt')
    assert result.returncode == 1 and not report['capture_complete']
    assert 'STORED_BOUNDARY_HASH_MISMATCH' in report['errors'][0]['error']
