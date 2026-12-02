"""Replay deterministic placement generation against recorded O leases.

Replay classifications describe the frozen kernel, not missing historical events.
No native motion or perception service is called.
"""
from collections import Counter
import math
from types import SimpleNamespace

import numpy as np

from .evidence import boundary_message
from .recorded_parameters import archived_configuration, checked_release_gap


def replay_pool(run, rows, request, plan, snapshot, archive, *, policy):
    from luggage_msgs.msg import SuctionTopDomainV2
    from moveit_msgs.srv import GetPlanningScene
    from luggage_perception.ros_suction_domain import domain_from_message
    from luggage_planning.joint_operation.candidates import centered_ranking_geometry, group_placement_positions
    from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
    from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
    from luggage_planning.placement_prior.requests import _placement_surface
    from luggage_planning.placement_prior.snapshot import build_private_snapshot
    from luggage_planning.placement_prior.contracts import Transform
    from luggage_packing.placement_query import placement_query
    from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume

    def message(boundary, kind):
        return boundary_message(run, next(r for r in rows if r['boundary'] == boundary), kind)

    domain = domain_from_message(message('domain_admission_input', SuctionTopDomainV2))
    baseline = message('scene_response', GetPlanningScene.Response).scene
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
    from luggage_description.scene_mesh_utils import container_model_name
    from scipy.spatial.transform import Rotation
    scene = load_scene_tf_config(archived_configuration(run, archive,
        package='luggage_description', parameter='scene_tf_config'))
    xyz, rpy = world_transform(scene, 'container_link')
    world_container = Transform(xyz, tuple(Rotation.from_euler('xyz', rpy).as_quat()))
    container = next(obj for obj in baseline.world.collision_objects if obj.id == container_model_name(scene))
    def transform(pose):
        return Transform((pose.position.x, pose.position.y, pose.position.z),
            (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w))
    actual = transform(container.pose).compose(transform(container.mesh_poses[0]))
    assert np.allclose(actual.translation, xyz, atol=1e-9)
    assert abs(np.dot(actual.quaternion_xyzw, world_container.quaternion_xyzw)) > 1 - 1e-12
    limits = load_attachment_geometry_policy(archived_configuration(run, archive,
        package='luggage_planning', parameter='attachment_geometry_config',
        default='config/attachment_geometry.yaml'))
    from luggage_planning.motion.planning_scene_client import BOX_OBJECT_ID
    # Reproduce the request's observable preferred-prefix bound. Any differing
    # effective producer cap must still pass the actual prefix/cardinality check.
    owner = SimpleNamespace(limits=limits, margin=policy['collision_margin_m'],
                            vertical_margin=policy['vertical_collision_margin_m'], slot_limit=request.candidate_limit,
                            pickup_id=BOX_OBJECT_ID)
    private = build_private_snapshot(snapshot.surface, baseline, plan.model_sha256,
        world_container, collision_margin_m=owner.margin, volume=snapshot.volume,
        vertical_collision_margin_m=owner.vertical_margin)
    placements = JointOperationPrepareNode._placements(owner, request, snapshot.surface, snapshot.volume,
        ranking_geometry=centered_ranking_geometry(domain, limits), ranking_snapshot=private)
    pool = group_placement_positions(placements)
    surface, _ = _placement_surface(snapshot.surface)
    bound = len(surface['state']) * len(surface['state'][0]) * 4
    query = placement_query(surface, domain.box_wdh, params=dict(top_n=bound, keep_rejected=bound),
        volume_verifier=KnownFreeVolume(evidence_from_volume(snapshot.volume)))
    candidates = query['candidates']
    assert len(candidates) == query['candidates_enumerated'], 'replay rejection retention truncated'
    by_id = {c['candidate_id']: c for c in candidates}
    assert len(pool) == sum(c['feasible'] for c in candidates)
    return dict(pool=pool, candidates=candidates, by_id=by_id, query=query,
                domain=domain, world_container=world_container, surface=surface, limits=limits)


def reconstruct_envelopes(run, rows, replay, admissions, plan, snapshot, *, policy):
    """Recover each attempted enclosure from its recorded measured contact."""
    from luggage_msgs.srv import EvaluateFrozenSuctionV2
    from luggage_planning.placement_prior.contracts import Transform
    from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
    from luggage_packing.attachment_geometry_adapter import placement_geometry
    from luggage_packing.placement_geometry import box_corners, rotation
    from luggage_packing.selected_pose_admission import SelectedPoseAdmission
    from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume
    from luggage_description.payload_geometry.transport import geometry_from_message
    from luggage_planning.place.waypoint_generator import PLACE_RELEASE_GAP_M
    release_gap = checked_release_gap(admissions, PLACE_RELEASE_GAP_M)
    domain = replay['domain']
    pick_box = Transform(domain.box_xyz_world, domain.box_quaternion_xyzw)
    geometries = {}
    for row in rows:
        if row['boundary'] != 'quality_frozen_response':
            continue
        response = boundary_message(run, row, EvaluateFrozenSuctionV2.Response)
        for contact in response.contacts:
            if not contact.accepted:
                continue
            contact_world = Transform.from_matrix(np.asarray(contact.world_from_contact_frame).reshape(4, 4))
            # Preserve production's operation order: digest bytes include
            # floating-point transform results, not only equivalent poses.
            tool_box = pick_box.inverse().compose(contact_world).inverse()
            geometry = freeze_geometry(domain.box_wdh, tool_box.translation, tool_box.quaternion_xyzw, replay['limits'])
            geometries[contact.query_id] = geometry
    for admission in admissions:
        candidate_id = admission['candidate_id']
        matches = [g for query_id, g in geometries.items()
                   if candidate_id.startswith(candidate_id.split(':')[0] + ':' + query_id + ':')]
        assert len(matches) == 1
        geometry = matches[0]
        assert geometry.digest() == admission['geometry_digest']
        adapted = placement_geometry(geometry)
        yaw = admission['heading_container_rad']
        quat = (0., 0., math.sin(yaw/2), math.cos(yaw/2))
        center, axes = adapted.at_release(admission['center_container'], quat, admission['release_gap_m'])
        assert np.allclose(center, admission['release_conservative_center_container'], atol=1e-9)
        admission['release_envelope_corners_container'] = box_corners(center, adapted.conservative_dimensions_wdh, axes).tolist()
        admission['settled_measured_corners_container'] = box_corners(admission['center_container'], domain.box_wdh, rotation(quat)).tolist()
        admission['tool_box_translation'] = list(geometry.t_tool_box_translation)
        admission['tool_box_quaternion_xyzw'] = list(geometry.t_tool_box_quaternion_xyzw)
    # Competing explanation: were *all* nominal floor options refused even
    # for the actually selected measured grasp? This is offline admission only,
    # and never proves that a robot route or another contact exists.
    geometry = geometry_from_message(plan.predicted_attachment)
    predicate = SelectedPoseAdmission(replay['surface'], domain.box_wdh,
        volume_verifier=KnownFreeVolume(evidence_from_volume(snapshot.volume)),
        geometry=placement_geometry(geometry), release_gap_m=release_gap,
        obstacle_margin_xyz=(policy['collision_margin_m'], policy['collision_margin_m'],
                             policy['vertical_collision_margin_m']))
    floor_sweep = []
    for candidate in replay['candidates']:
        if candidate['feasible'] and abs(candidate['support_layer_z']) < 1e-8:
            reason = predicate(candidate)
            floor_sweep.append(dict(candidate_id=candidate['candidate_id'], reason=reason,
                                   center_container=candidate['center_container']))
    return floor_sweep


def classify_candidate(candidate, region_width, maximum_depth):
    return dict(layer='floor' if abs(candidate['support_layer_z']) < 1e-8 else 'upper',
        support_z_floor_relative_m=candidate['support_layer_z'],
        depth_region=max(0, int(math.floor((maximum_depth - candidate['depth_m'] + 1e-9) / region_width))),
        heading_deg=round(math.degrees(candidate['heading_theta'])) % 360)


def counts_by_class(candidates, region_width, maximum_depth):
    counts = Counter()
    for candidate in candidates:
        cls = classify_candidate(candidate, region_width, maximum_depth)
        counts[(cls['layer'], cls['support_z_floor_relative_m'], cls['depth_region'], cls['heading_deg'])] += 1
    return [dict(layer=k[0], support_z_floor_relative_m=k[1], depth_region=k[2], heading_deg=k[3], count=v)
            for k, v in sorted(counts.items())]


def trajectory_summary(plan):
    result = []
    for leg in plan.legs:
        trajectory = leg.trajectory.trajectory
        points = trajectory.points
        q = np.array([point.positions for point in points])
        durations = np.array([point.time_from_start.sec + point.time_from_start.nanosec / 1e9 for point in points])
        result.append(dict(name=leg.name, point_count=len(points), duration_s=float(durations[-1]),
            joint_names=list(trajectory.joint_names), start_q_rad=q[0].tolist(), end_q_rad=q[-1].tolist(),
            joint_travel_rad=np.abs(np.diff(q, axis=0)).sum(axis=0).tolist(),
            joint_span_rad=np.ptp(q, axis=0).tolist(),
            edges=[dict(duration_s=float(durations[i+1]-durations[i]), delta_q_rad=(q[i+1]-q[i]).tolist())
                   for i in range(len(q)-1)]))
    return result
