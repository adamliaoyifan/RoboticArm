"""Installed regression for the archived carry failure at step 67/91."""
import json
from pathlib import Path
import time

from ament_index_python.packages import get_package_prefix
from luggage_msgs.srv import ValidateRouteV2
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message, serialize_message

from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.evidence import atomic_json, sha256
from luggage_decision_tools.tilt_audit import audit

EVIDENCE = Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence')
ARCHIVE = EVIDENCE / 'planning_cpp_joint_decision_mvp/20261211/attempt02/offline_failure_replay01'
MODEL = EVIDENCE / 'planning_p0a_self_collision_repair/20261211/gen2/g2r/inputs03_seed0/self_collision'


def test_lift_until_clear_then_descend_with_same_grasp(tmp_path):
    replay = json.loads((ARCHIVE / 'replay_input.json').read_text())
    old = json.loads((ARCHIVE / 'core_result.json').read_text())['attempts'][0]
    assert old['motion_failure']['segment_index'] == 67
    original = Path(replay['scene_cdr_path']).read_bytes()
    assert sha256(original) == replay['scene_sha256']
    moved = deserialize_message(original, PlanningScene)
    pedestal = next(o for o in moved.world.collision_objects if o.id == 'robot_pedestal')
    pedestal.pose.position.x += 5.
    prefix = Path(get_package_prefix('luggage_decision_core')).parent
    urdf = MODEL / 'model.urdf'
    with CoreClient(prefix, tmp_path / 'core', urdf=urdf, srdf=MODEL / 'model.srdf') as core:
        for name, scene, overflight in [('original', original, True),
                                        ('moved', serialize_message(moved), False)]:
            scene_path = tmp_path / (name + '.cdr')
            scene_path.write_bytes(scene)
            route_path = tmp_path / (name + '_route.cdr')
            request = dict(replay, operation='replay_first_attempt', direct_certification=False,
                           capture_folder=str(tmp_path / name), failure_path=str(route_path),
                           scene_cdr_path=str(scene_path), scene_sha256=sha256(scene),
                           request_start_steady_s=time.monotonic())
            result = core.call(request)
            atomic_json(tmp_path / (name + '.json'), result)
            assert result['complete'] and result['offline_replay_only']
            assert not result.get('certificate') and not result['execution_authority']
            attempt, = result['attempts']
            assert attempt['pedestal_overflight'] is overflight
            for field in ('placement', 'box_from_tool', 'pick_contact_offset_box_m'):
                assert attempt[field] == old[field]
            direct = [p['target'] for p in attempt['endpoint_probes']
                      if p['endpoint'] != 'pedestal_overflight']
            assert direct == [p['target'] for p in old['endpoint_probes']]
            if overflight:
                via = attempt['endpoint_probes'][3]['target']['translation']
                assert via[:2] == direct[3]['translation'][:2]
                assert via[2] == direct[2]['translation'][2] > direct[3]['translation'][2]
            route = deserialize_message(route_path.read_bytes(), ValidateRouteV2.Request)
            assert len(route.legs) == 6
            assert audit(route, urdf.read_text(), attempt['box_from_tool'])['certified']
