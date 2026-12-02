"""SelectPlacePathV2 read-only O adapter, with no alternate placement policy."""
from dataclasses import replace
import hashlib
import json
import math
import threading
import time

import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from moveit_msgs.msg import PlanningScene

from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.payload_geometry.phases import PLACE_RELEASE_GAP_M
from luggage_mapping.source import map_source_to_message
from luggage_planning.joint_operation.aperture import ApertureRouter
from luggage_planning.joint_operation.aperture_geometry import ApertureGeometry
from luggage_planning.joint_operation.endpoints import NativeOperationEndpointPort
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.joint_operation.place_targets import placement_waypoints
from luggage_planning.joint_operation.planner import OperationCandidate
from luggage_planning.joint_operation.scenes import build_operation_scenes
from luggage_planning.motion.planning_scene_client import BOX_OBJECT_ID
from luggage_planning.place.place_service import request_dict
from luggage_planning.adapters.trajectory_records import _route_motion_messages, _route_carry_segments
from luggage_planning.placement_prior.contracts import Transform, finite_tuple
from luggage_planning.standalone.context import ReadOnlyPlanningContext, requested_source, scene_joints
from luggage_planning.standalone.payload_scene import phase_scene
from luggage_planning.standalone.place_path import CarriedPlacementPlanner
from luggage_planning.standalone.ports import motion_planner


def pose(record):
    return Transform(record['position'], record['quaternion_xyzw'])


def same_transform(left, right):
    return (np.allclose(left.translation, right.translation, atol=1e-9, rtol=0.)
        and abs(np.dot(left.quaternion_xyzw, right.quaternion_xyzw)) >= 1.-1e-12)


def admit_select_inputs(request, captured, context, geometry):
    """Old redundant fields must agree; none overrides the canonical owners."""
    from luggage_planning.placement_prior.requests import _placement_surface
    incoming, current = request['surface'], captured.surface.record()
    keys = ('floor_z_container', 'ceiling_z_container', 'resolution_m',
            'origin_xy_container', 'state', 'surface_z_container')
    if (request['geometry_hash'] != captured.source.geometry_hash
            or request['map_revision'] != captured.source.map_revision
            or any(incoming[key] != current[key] for key in keys)):
        raise ValueError('SELECT_SURFACE_SOURCE_MISMATCH')
    surface, _ = _placement_surface(captured.surface)
    if tuple(request['inner_size']) != tuple(surface['inner_size']):
        raise ValueError('SELECT_INNER_SIZE_MISMATCH')
    transform = request['container_transform']
    if not same_transform(context.container, Transform(transform['translation'], transform['quaternion_xyzw'])):
        raise ValueError('SELECT_CONTAINER_TRANSFORM_MISMATCH')
    if tuple(request['box_wdh']) != geometry.measured_dimensions_wdh:
        raise ValueError('ATTACHMENT_MEASUREMENT_MISMATCH')
    tool_box = Transform(geometry.t_tool_box_translation, geometry.t_tool_box_quaternion_xyzw)
    if not same_transform(pose(request['grasp']), tool_box.inverse()):
        raise ValueError('SELECT_GRASP_GEOMETRY_MISMATCH')
    start = finite_tuple(request['start_joints'], 6, 'select start')
    if not context.model.matches(start, context.container.compose(pose(request['start_tcp']))):
        raise ValueError('SELECT_START_TCP_FK_MISMATCH')
    return start, tool_box


class IndependentSelectService:
    def __init__(self, node, scene_config, *, record):
        self.context = ReadOnlyPlanningContext(node, scene_config, record=record)
        shared = motion_planner(self.context, record=record)
        param = self.context.param
        router = ApertureRouter(ApertureGeometry.from_scene(scene_config), self.context.model,
            shared.ik, shared.connections, hull=descriptor_from_scene_config(scene_config),
            max_points=param('aperture_max_points_per_heading', 6),
            max_seeds=param('aperture_max_ik_seeds', 3))
        endpoints = NativeOperationEndpointPort(node, recorder=lambda kind,value:record('select_local_'+kind,value))
        self.planner = CarriedPlacementPlanner(self.context.model, endpoints, router, shared.certifier,
            velocity_scale=shared.velocity_scale, acceleration_scale=shared.acceleration_scale)
        self.record, self.lock = record, threading.Lock()

    def handle(self, message, response):
        if not self.lock.acquire(blocking=False):
            response.reason_code = 'INDEPENDENT_SELECT_BUSY'
            return response
        trace, began = [], time.monotonic()
        try:
            self.record('independent_select_request', message)
            if not math.isfinite(message.budget_s) or not 0 < message.budget_s <= 300:
                raise ValueError('BOUNDED_SELECT_BUDGET_REQUIRED')
            deadline = began+message.budget_s
            request = request_dict(message)
            # The O diagnostic captures the attached body's exact geometry but
            # has no live instance/generation owner. Do not silently authenticate
            # a legacy identity claim using caller-supplied metadata.
            if request['box_id'] or request['generation']:
                raise ValueError('SELECT_ATTACHMENT_IDENTITY_UNAVAILABLE')
            geometry = request['conservative_geometry']
            expected = requested_source(message.map_source, required=True)
            captured, baseline, snapshot, query = self.context.capture(request_id=message.request_id,
                scene_revision=request['scene_revision'], deadline=deadline, expected_source=expected)
            start, tool_box = admit_select_inputs(request, captured, self.context, geometry)
            _, stamp = scene_joints(baseline)
            tool = Transform.from_matrix(self.context.model.urdf.tcp(list(start), self.context.model.path))
            world_box = tool.compose(tool_box)
            # Validate the actual attachment before constructing hypothetical
            # release/retreat scenes. Preserve every unrelated scene object.
            bound = phase_scene(snapshot, geometry=geometry, world_box=world_box, loaded=True)
            scene = deserialize_message(bound.scene_cdr, PlanningScene)
            scene.robot_state.attached_collision_objects = []
            raw = serialize_message(scene)
            unloaded = replace(bound, scene_cdr=raw, scene_content_hash=hashlib.sha256(raw).hexdigest())
            admission = BoundPlacementAdmission(captured.surface, captured.volume, self.context.container,
                release_gap_m=PLACE_RELEASE_GAP_M,
                obstacle_margin_xyz=(self.context.margin,self.context.margin,self.context.vertical_margin))
            for index, slot in enumerate(request['slots']):
                if time.monotonic() >= deadline:
                    raise ValueError('SELECT_DEADLINE')
                settled_container = pose(slot)
                verdict = admission.check(geometry, settled_container)
                trace.append(('placement_admission',index,verdict))
                if not verdict['accepted']:
                    continue
                settled, released, target, entry, retreat = placement_waypoints(
                    self.context.container, settled_container, tool_box.inverse(),
                    measured_height=geometry.measured_dimensions_wdh[2])
                scenes = build_operation_scenes(unloaded, pickup_object_id=BOX_OBJECT_ID, geometry=geometry,
                    world_from_pick_box=world_box, world_from_settled_box=settled)
                candidate = OperationCandidate('select:'+str(index),world_box,tool,released,target,settled,
                    geometry,scenes,tool,tool,entry,retreat)
                try:
                    plan = self.planner.plan(candidate,start,request_id=message.request_id,
                        stamp_ns=stamp,deadline=deadline,trace=trace)
                except ValueError as error:
                    trace.append(('route_rejected',index,str(error)))
                    continue
                self.context.recheck(captured,baseline,query,deadline)
                from luggage_planning.adapters.trajectory_records import _leg_record
                from luggage_planning.joint_operation.certification import _trajectory
                records = [_leg_record(leg.name,_trajectory(leg),message.request_id,
                    request['scene_revision'],stamp) for leg in plan.legs]
                response.motion_segments = _route_motion_messages(records,request)
                response.carry_segments = _route_carry_segments(records,request)
                response.slot_index = index
                response.path_hash = hashlib.sha256(repr((captured.source,geometry.digest(),plan)).encode()).hexdigest()
                if response.path_hash in request['excluded_ids']:
                    trace.append(('route_excluded',index,response.path_hash))
                    response.path_hash = ''
                    continue
                response.selection_id = response.path_hash
                response.path_source = 'joint_operation_native_core'
                response.map_source = map_source_to_message(captured.source)
                response.geometry_digest = geometry.digest()
                response.certificate_ids = list(plan.certificate_ids)
                response.success = True
                response.reason_code = 'READ_ONLY_PLACEMENT_CERTIFIED'
                break
            else:
                raise ValueError('NO_CERTIFIED_CARRIED_PLACEMENT')
        except Exception as error:
            response.success = False
            response.reason_code = str(error)
            response.slot_index = -1
            response.motion_segments = []
            response.carry_segments = []
        finally:
            response.rows_json = json.dumps(trace)
            response.stage_timings_json = json.dumps(dict(total_ms=(time.monotonic()-began)*1000.))
            try:
                self.record('independent_select_response', response)
            finally:
                self.lock.release()
        return response
