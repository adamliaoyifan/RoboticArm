import hashlib
import json

import pytest

pytest.importorskip('moveit_msgs.msg')
from geometry_msgs.msg import Point
from moveit_msgs.msg import CollisionObject, PlanningScene
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from shape_msgs.msg import Mesh, MeshTriangle

from luggage_planning.placement_prior.snapshot import proposal_scene_hash
from test_placement_prior_snapshot import ordering_fixture


def canonical(fields):
    return json.dumps(fields, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


def test_mesh_scene_hashes_match_rosidl_and_leave_baseline_intact():
    scene, snapshot = ordering_fixture()
    joints = scene.robot_state.joint_state
    joints.header.stamp.sec = 17
    joints.velocity = [-0.0]
    joints.effort = [0.125]
    scene.world.octomap.octomap.data = [-128, 0, 127]
    mesh = Mesh(vertices=[Point(x=-0.0), Point(y=1.0), Point(z=1.0)],
                triangles=[MeshTriangle(vertex_indices=[0, 1, 2])])
    scene.world.collision_objects.extend([
        CollisionObject(id='底', meshes=[mesh]),
        CollisionObject(id='placement-prior-occ-stale')])
    before = canonical(message_to_ordereddict(scene))
    result = snapshot(scene)
    assert canonical(message_to_ordereddict(scene)) == before

    expected = json.loads(before)
    expected['world']['collision_objects'].pop()
    decoded = deserialize_message(result.scene_cdr, PlanningScene)
    assert canonical(message_to_ordereddict(decoded)) == canonical(expected)
    assert result.scene_content_hash == hashlib.sha256(canonical(expected)).hexdigest()
    joint = expected['robot_state']['joint_state']
    del joint['header']['stamp'], joint['position'], joint['velocity'], joint['effort']
    proposal = hashlib.sha256(canonical(expected)).hexdigest()
    assert result.proposal_scene_hash == proposal_scene_hash(decoded) == proposal
