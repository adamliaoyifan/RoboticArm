"""Read-only frozen-world adapter around the installed preparation callback.

Only map/scene acquisition is replaced by a verified immutable fixture. The
production candidate generator, contact kernel, native ports, timing, complete
certification and finalization still run. No fixture can authorize live motion.
"""
import copy
import json
import time

from connection_backend_replay import payload
from preparation_replay_context import boundary_messages, measured_context, frozen_map, require_configurations


class FrozenMapPort:
    def __init__(self, snapshot):
        self.snapshot = snapshot

    def planning_current(self, snapshot, *, deadline):
        if time.monotonic() >= deadline:
            return False
        return (snapshot.source == self.snapshot.source
                and snapshot.surface == self.snapshot.surface
                and snapshot.volume == self.snapshot.volume)


def build_fixture(folder, report, case_index, *, cargo_inputs=None):
    from luggage_mapping.observer import ObserverConfiguration

    require_configurations(folder,report)
    launch = json.loads(payload(folder,report['launch']))
    case = report['cases'][case_index]
    messages = list(boundary_messages(folder,case))
    context,request,original_binding = measured_context(folder,case,messages)
    configuration = ObserverConfiguration.load(launch['map_owner']['geometry_file'],
                                               launch['map_owner']['config_file'])
    baseline = next(value.scene for kind,value in messages if kind == 'scene_response')
    cargo_geometry_json = ()
    if cargo_inputs is not None:
        from canonical_preparation_inputs import apply_frozen_authorities
        from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
        from scipy.spatial.transform import Rotation
        translation, rpy = world_transform(load_scene_tf_config(launch['resolved']['scene_tf_config']), 'container_link')
        cargo_geometry_json = apply_frozen_authorities(cargo_inputs,
            (folder/'manifest.json').read_bytes(), case_index, baseline,
            (translation, Rotation.from_euler('xyz',rpy).as_quat()))
    snapshot = frozen_map(configuration,messages,request,launch['scene_revision'],
                          cargo_geometry_json=cargo_geometry_json)
    return dict(launch=launch,case=case,request=request,context=context,snapshot=snapshot,
                baseline=baseline,original_binding=original_binding)


def parameters(folder, report, fixture, evidence, configuration, *, repair):
    from scipy.spatial.transform import Rotation
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
    from luggage_sim_runtime.operation_launch import operation_search_parameters

    launch = fixture['launch']; resolved = launch['resolved']
    scene = resolved['scene_tf_config']
    translation,rpy = world_transform(load_scene_tf_config(scene),'container_link')
    common = dict(use_sim_time=True,frame_scene_revision=launch['scene_revision'],
        robot_description=payload(folder,report['urdf']).decode(),
        robot_description_semantic=payload(folder,report['srdf']).decode(),
        container_translation=list(translation),
        container_quaternion_xyzw=Rotation.from_euler('xyz',rpy).as_quat().tolist(),
        observer_geometry_file=launch['map_owner']['geometry_file'],
        observer_config_file=launch['map_owner']['config_file'],
        map_backend='observer',map_static_environment=True,scene_tf_config=scene,
        **launch['collision_policy'])
    prepare = dict(common,**operation_search_parameters(resolved),
        **configuration.prepare_parameters,connection_guide_repair_enabled=repair,
        connection_max_edge_s=float(resolved['operation_connection_max_edge_s']),
        placement_batch_size=int(resolved['operation_placement_batch_size']),
        max_native_candidates=int(resolved['operation_max_native_candidates']),
        max_branch_attempts=int(resolved['operation_max_branch_attempts']),
        max_branch_attempts_per_candidate=int(resolved['operation_max_branch_attempts_per_candidate']),
        max_contact_proposals_per_direction=int(resolved['operation_max_contact_proposals_per_direction']),
        atlas_prefer_branch_quality=str(resolved['operation_atlas_prefer_branch_quality']).lower()=='true',
        max_preparation_budget_s=float(resolved['operation_prepare_budget_s']),
        issued_plan_lifetime_s=float(launch['issued_plan_lifetime_s']),
        successful_path_cache_directory=str(evidence/'proposal_cache'),
        evidence_dir=str(evidence/'prepare'),**launch['operation_atlas']['parameters'])
    return common,prepare


def create_prepare_node(fixture, overrides):
    from rclpy.parameter import Parameter
    from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode

    class FrozenWorldPrepareNode(JointOperationPrepareNode):
        def _capture_map(self, request, deadline, *, latest=False):
            value = fixture['snapshot']
            if (time.monotonic() >= deadline or request.request_id != fixture['request'].request_id
                    or request.expected_map_epoch != value.source.epoch
                    or request.expected_map_revision != value.source.map_revision):
                raise ValueError('FROZEN_PREPARATION_MAP_IDENTITY_OR_DEADLINE')
            return value.surface,value.volume,value.source

        def _scene(self, deadline):
            if time.monotonic() >= deadline:
                raise ValueError('FROZEN_PREPARATION_SCENE_DEADLINE')
            return self.static_world.admit(copy.deepcopy(fixture['baseline']))

    node = FrozenWorldPrepareNode(parameter_overrides=[Parameter(name,value=value)
        for name,value in overrides.items()])
    node.map_port = FrozenMapPort(fixture['snapshot'])
    return node
