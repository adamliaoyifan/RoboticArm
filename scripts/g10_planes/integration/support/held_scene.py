"""Private S20 world and payload. Never connected to an executing owner."""
from dataclasses import dataclass, replace
from hashlib import sha256
from pathlib import Path
from subprocess import check_output
from xml.etree import ElementTree

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message

from luggage_description.deploy_manifest import semantic_srdf_text
from luggage_description.placement_rotation import placement_rotation
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from luggage_planning.placement_prior.contracts import Snapshot, Transform
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.joint_operation.place_targets import placement_waypoints
from luggage_planning.joint_operation.planner import OperationCandidate
from luggage_planning.joint_operation.scenes import _box, build_operation_scenes, validate_phase_payloads
from luggage_planning.motion.planning_scene_client import set_acm_pair
from luggage_planning.motion.static_workspace import static_workspace_boxes

from .workload import INNER

DESCRIPTION = Path(get_package_share_directory('luggage_description'))
CONFIG = DESCRIPTION / 'config/scene_tf_deploy_update.yaml'
WORLD = Transform((-1.5, 0., .53), (0., 0., 0., 1.))
# The same outside, downward-facing state for every box and directed target.
Q_HOLD = (0.5520317325, -1.8501583628, 2.0275001776, -1.7427992632, -1.5674976177, -2.5895744319)


def s20_model():
    helper = Path(get_package_prefix('luggage_description'))/'lib/luggage_description/xacro_robot_with_scene_base'
    xml = check_output([helper, DESCRIPTION/'urdf/elfin_s20_with_camera.urdf.xacro', CONFIG], text=True)
    semantic = semantic_srdf_text((DESCRIPTION/'config/S20_with_camera.srdf').read_text())
    return xml, semantic


def controlled_world(stack, initial):
    scene = PlanningScene(robot_model_name='S20')
    scene.robot_state.joint_state.name = list(OPERATION_JOINTS)
    scene.robot_state.joint_state.position = list(Q_HOLD)
    for pair in ElementTree.fromstring(stack.robot_description_semantic).findall('disable_collisions'):
        set_acm_pair(scene.allowed_collision_matrix, pair.get('link1'), pair.get('link2'), True)
    obstacles = scene.world.collision_objects
    for box in static_workspace_boxes(yaml.safe_load(CONFIG.read_text())):
        obstacles.append(_box(box.object_id, box.dimensions,
            Transform(box.centre_world, box.quaternion_world_xyzw), 'world'))
    # Controlled empty cuboid, open at +X. All walls extend away from the usable volume.
    x, y, z = (n * initial.volume.resolution_m for n in initial.volume.dimensions_xyz)
    if (x, y, z) != INNER or initial.volume.origin_container != (-.6, -.6, 0.):
        raise ValueError('CONTROLLED_CUBOID_REQUIRED')
    wall = .02
    for name, size, center in (
        ('floor', (x, y, wall), (0., 0., -wall/2)),
        ('roof', (x, y, wall), (0., 0., z+wall/2)),
        ('rear', (wall, y, z), (-(x+wall)/2, 0., z/2)),
        ('left', (x, wall, z), (0., (y+wall)/2, z/2)),
        ('right', (x, wall, z), (0., -(y+wall)/2, z/2)),
    ):
        pose = WORLD.compose(Transform(center, (0., 0., 0., 1.)))
        obstacles.append(_box('cuboid_'+name, size, pose, 'world'))
    source = initial.source
    if (source.initialization_id != 'held-s0-initial' or source.observed_revision != 0
            or source != initial.volume.source or set(initial.volume.states) != {1}
            or not all(initial.volume.active)):
        raise ValueError('DECLARED_EMPTY_ONLY')
    return Snapshot(source.scene_revision, source.map_revision, source.geometry_hash,
        stack.model.model_sha256, WORLD, initial.surface.surface_cdr, serialize_message(scene))


def known_geometry(wdh):
    # T_tcp_box has a positive local Z for the down-facing contact frame.
    return freeze_geometry(wdh, (0., 0., wdh[2]/2), (1., 0., 0., 0.),
                           EnvelopeLimits(0., (0., 0., 0.), (0., 0.), 0.))


def tcp(model, q):
    return Transform.from_matrix(model.urdf.tcp(q, model.path))


@dataclass(frozen=True)
class HeldCase:
    name: str
    wdh: tuple
    world: Snapshot
    start_tcp: Transform

    @property
    def geometry(self):
        return known_geometry(self.wdh)

    @property
    def tcp_from_box(self):
        geometry = self.geometry
        return Transform(geometry.t_tool_box_translation, geometry.t_tool_box_quaternion_xyzw)

    def scenes(self, settled):
        base = decode_scene(self.world.scene_cdr)
        if any(obj.id == self.name for obj in base.world.collision_objects):
            raise ValueError("DUPLICATE_HELD_OBJECT")
        joints = base.robot_state.joint_state
        if tuple(joints.name) != OPERATION_JOINTS or tuple(joints.position) != Q_HOLD:
            raise ValueError("START_SCENE_MISMATCH")
        fields = dict(pickup_object_id=self.name, geometry=self.geometry,
            world_from_pick_box=self.start_tcp.compose(self.tcp_from_box),
            world_from_settled_box=settled)
        scenes = build_operation_scenes(self.world, **fields)
        validate_phase_payloads([decode_scene(s.scene_cdr) for s in
            (scenes.pick, scenes.carry, scenes.retreat)], **fields)
        return scenes

    def candidate(self, target):
        rot = placement_rotation(target.quaternion_xyzw)
        settled, released, tool, entry, retreat = placement_waypoints(
            self.world.world_from_container, target, self.tcp_from_box.inverse(),
            measured_height=rot.extents(self.wdh)[2], depth_up=rot.depth_up)
        # The native PLACE adapter uses the unloaded baseline, never requests a pickup.
        return OperationCandidate(self.name, self.start_tcp.compose(self.tcp_from_box),
            self.start_tcp, released, tool, settled, self.geometry,
            self.scenes(settled), self.start_tcp, self.start_tcp, entry, retreat)


def with_feedback(snapshot, actual, *, obstacle=None):
    if sha256(snapshot.scene_cdr).hexdigest() != snapshot.identity[-1]:
        raise ValueError("STALE_FEEDBACK_SCENE")
    scene = decode_scene(snapshot.scene_cdr)
    joints = scene.robot_state.joint_state
    if tuple(joints.name) != OPERATION_JOINTS or len(actual) != len(joints.name):
        raise ValueError('FEEDBACK_JOINT_ORDER_MISMATCH')
    joints.position = list(actual)
    if obstacle is not None:
        scene.world.collision_objects.append(_box(
            'retreat_obstruction', (.08, .08, .08), obstacle, 'world'))
    raw = serialize_message(scene)
    return replace(snapshot, scene_cdr=raw, scene_content_hash=sha256(raw).hexdigest(),
                   proposal_scene_hash='')
