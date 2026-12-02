"""One read-only O/full-model capture boundary for independent V2 tools.

This context cannot apply a scene, publish occupancy, operate vacuum or move a
controller. It captures the same owner lease and static-scene admission used by
the complete-operation planner. A returned plan is evidence, not an execution
grant; the execution owner must still admit it at dispatch.
"""
import math

from scipy.spatial.transform import Rotation

from luggage_description.scene_tf_config_utils import world_transform
from luggage_mapping.source import map_source_from_message, same_planning_source_identity
from luggage_planning.joint_operation.certification import EndpointModel
from luggage_planning.joint_operation.map_inputs import operation_map_port
from luggage_planning.joint_operation.rpc import OperationRpc
from luggage_planning.joint_operation.scene_admission import StaticWorldAdmission
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.snapshot import build_private_snapshot, proposal_scene_hash


class ReadOnlyPlanningContext:
    def __init__(self, node, scene_config, *, record):
        from moveit_msgs.srv import GetPlanningScene
        from uld_occ_observer.srv import GetValidity
        self.node, self.record = node, record
        def param(name, default):
            return node.get_parameter(name).value if node.has_parameter(name) else node.declare_parameter(name, default).value
        self.param = param
        xml, semantic = param('robot_description', ''), param('robot_description_semantic', '')
        if not xml or not semantic:
            raise ValueError('EXPLICIT_FULL_MODEL_REQUIRED_FOR_INDEPENDENT_PLANNING')
        self.model = EndpointModel(xml, semantic, position_tolerance_m=.002, orientation_tolerance_rad=.02)
        xyz, rpy = world_transform(scene_config, 'container_link')
        self.container = Transform(xyz, tuple(Rotation.from_euler('xyz', rpy).as_quat()))
        self.static = StaticWorldAdmission(scene_config, self.container)
        self.rpc = OperationRpc(record)
        self.map = operation_map_port(node, backend='observer', scene_config=scene_config,
            param=param, call=self.rpc.call, recorder=record)
        self.scene_client = node.create_client(GetPlanningScene, '/get_planning_scene')
        self.validity = node.create_client(GetValidity, param('observer_prefix', '/uld_occ_observer')+'/get_validity')
        # Deployment policy, applied once to O obstacles. Attachment uncertainty
        # remains in the geometry owner's enclosure and is never rebuilt here.
        self.margin = float(param('collision_margin_m', .05))
        self.vertical_margin = float(param('vertical_collision_margin_m', self.margin))
        if any(not math.isfinite(v) or v < 0 for v in (self.margin, self.vertical_margin)):
            raise ValueError('FINITE_NONNEGATIVE_COLLISION_POLICY_REQUIRED')

    def capture(self, *, request_id, scene_revision, deadline, expected_source=None):
        from moveit_msgs.msg import PlanningSceneComponents as Components
        from moveit_msgs.srv import GetPlanningScene
        from uld_occ_observer.srv import GetValidity
        configured = str(self.param('frame_scene_revision', ''))
        if not request_id.strip() or not scene_revision.strip():
            raise ValueError('REQUEST_AND_SCENE_IDENTITY_REQUIRED')
        if configured and configured != scene_revision:
            raise ValueError('SCENE_REVISION_MISMATCH')
        validity = self.rpc.call(self.validity, GetValidity.Request(), deadline, 'standalone_validity')
        captured = self.map.capture(scene_revision=scene_revision, request_id=request_id,
            expected_epoch=str(validity.epoch), expected_revision=None, deadline=deadline, require_latest=False)
        # Bind the requested provenance; native-content equality is insufficient.
        if expected_source is not None and not same_planning_source_identity(captured.source, expected_source):
            raise ValueError('INDEPENDENT_MAP_SOURCE_MISMATCH')
        query = GetPlanningScene.Request()
        query.components.components = (Components.SCENE_SETTINGS | Components.ROBOT_STATE |
            Components.ROBOT_STATE_ATTACHED_OBJECTS | Components.WORLD_OBJECT_NAMES |
            Components.WORLD_OBJECT_GEOMETRY | Components.OCTOMAP | Components.TRANSFORMS |
            Components.ALLOWED_COLLISION_MATRIX | Components.LINK_PADDING_AND_SCALING)
        baseline = self.static.admit(self.rpc.call(self.scene_client, query, deadline, 'standalone_scene').scene)
        snapshot = build_private_snapshot(captured.surface, baseline, self.model.model_sha256, self.container,
            collision_margin_m=self.margin, vertical_collision_margin_m=self.vertical_margin, volume=captured.volume)
        return captured, baseline, snapshot, query

    def recheck(self, captured, baseline, query, deadline):
        if not self.map.current(captured.source, deadline=deadline):
            raise ValueError('INDEPENDENT_MAP_CHANGED')
        latest = self.static.admit(self.rpc.call(self.scene_client, query, deadline, 'standalone_scene_recheck').scene)
        if proposal_scene_hash(latest) != proposal_scene_hash(baseline):
            raise ValueError('INDEPENDENT_WORLD_CHANGED')


def requested_source(message, *, required):
    """Empty means capture now only where the public diagnostic permits it."""
    if not message.bound:
        if required:
            raise ValueError('BOUND_MAP_SOURCE_REQUIRED')
        return None
    source = map_source_from_message(message)
    if source is None and required:
        raise ValueError('BOUND_MAP_SOURCE_REQUIRED')
    return source


def scene_joints(scene):
    from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
    from luggage_planning.placement_prior.contracts import finite_tuple
    joint_state = scene.robot_state.joint_state
    if len(joint_state.name) != len(set(joint_state.name)):
        raise ValueError('DUPLICATE_SCENE_JOINT')
    values = dict(zip(joint_state.name, joint_state.position))
    positions = finite_tuple((values[name] for name in OPERATION_JOINTS), 6, 'scene joints')
    stamp = int(joint_state.header.stamp.sec)*10**9+int(joint_state.header.stamp.nanosec)
    return positions, stamp
