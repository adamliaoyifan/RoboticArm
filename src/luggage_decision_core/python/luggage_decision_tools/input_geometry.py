"""Lossless observed-raster DTO adaptation and frozen perception fixture queries.

This module performs no placement search. Contact proposal positions originate
in the installed C++ binder; the unchanged perception quality owner judges them.
Every adapter/evaluator call belongs inside the request's end-to-end deadline.
"""
from dataclasses import asdict
import math
import time
import numpy as np
from scipy.spatial.transform import Rotation
from luggage_description.operation_ratios import MIN_SUPPORT_RATIO, checked_ratio, replay_ratios
from luggage_description.payload_geometry.payload_envelope import departure_fields
from .motion_rehearsal import pose
from .evidence import sha256


def rectangles(values):
    """Exact equal-value rectangle encoding. None means no admitted observation."""
    active={};result=[]
    for ix,row in enumerate(values):
        runs={};start=0
        while start<len(row):
            value=row[start];end=start+1
            while end<len(row) and row[end]==value:end+=1
            if value is not None:runs[(start,end,value)]=None
            start=end
        for key,first in list(active.items()):
            if key not in runs:result.append((first,ix,*key));del active[key]
        for key in runs:active.setdefault(key,ix)
    for key,first in active.items():result.append((first,len(values),*key))
    return result


def floor_contacts(surface, volume, hull):
    """Clip sensor-free bottom cells to the calibrated interior floor.

    Retain the original unknown surface and every blocked volume cell. These
    partial columns cannot establish known area under an elevated placement.
    """
    nx, ny, _ = volume.dimensions_xyz
    pitch = volume.resolution_m
    ox, oy, floor = volume.origin_container
    if (floor != hull.floor_z or floor != surface['floor_z_container']
            or pitch != surface['resolution_m']
            or (ox, oy) != tuple(surface['origin_xy_container'])
            or surface['geometry_hash'] != hull.geometry_hash):
        raise ValueError('FLOOR_SUPPORT_GRID_MISMATCH')

    def bottom(data):
        return np.frombuffer(data, dtype=np.uint8, count=nx*ny).reshape(ny, nx).T

    active = np.asarray(volume.active[:nx*ny], dtype=bool).reshape(ny, nx).T
    state = np.asarray(surface['state'])
    # A fully observed column retains its existing clearance semantics.
    full = (state == 'free') & (np.asarray(surface['confidence']) == 'sensor')
    eligible = (active & (full | (state == 'unknown')) &
                (bottom(volume.states) == 1) & (bottom(volume.evidence_sources) == 1))
    max_y = hull.chamfer.floor_y if hull.chamfer is not None else hull.half_y
    for x0, x1, y0, y1, complete in rectangles(np.where(eligible, full, None).tolist()):
        lower = [max(-hull.half_x, ox+x0*pitch), max(-hull.half_y, oy+y0*pitch), floor]
        upper = [min(hull.half_x, ox+x1*pitch), min(max_y, oy+y1*pitch), floor]
        if lower[0] < upper[0] and lower[1] < upper[1]:
            patch = dict(lower=lower, upper=upper, z_container=floor, observed=True,
                         authority=volume.source.content_sha256)
            if not complete:
                patch['floor_only'] = True
            yield patch


def geometry_dto(fixture):
    from luggage_description.operation_defaults import NATIVE_SUPPORT, support_thresholds_from_json
    from luggage_description.scene_tf_config_utils import load_scene_tf_config
    launch = fixture['launch']
    resolved = launch['resolved']
    if 'support_policy' in launch:
        receipt = launch['support_policy']
        if isinstance(receipt, dict):
            policy, thresholds = receipt.get('policy'), receipt.get('thresholds')
        else:
            policy, thresholds = receipt, launch.get('support_thresholds')
    elif 'operation_support_policy' in resolved or resolved.get('operation_support_thresholds_json'):
        policy = resolved.get('operation_support_policy', NATIVE_SUPPORT)
        thresholds = support_thresholds_from_json(policy, resolved.get('operation_support_thresholds_json', ''))
    else:
        policy = resolved.get('support_policy', NATIVE_SUPPORT)
        thresholds = resolved.get('support_thresholds')
    if not isinstance(policy, str):
        raise ValueError('INVALID_SUPPORT_POLICY')
    return observed_geometry(load_scene_tf_config(resolved['scene_tf_config']),
                             fixture['snapshot'], fixture['raw_scene'],
                             min_support_ratio=replay_ratios(launch).min_support_ratio,
                             support_policy=policy, support_thresholds=thresholds,
                             bearing_policy=launch.get('bearing_policy', 'execute'),
                             eval_placement_inset_m=resolved.get('eval_placement_inset_m', 0.))


def checked_inset(value):
    """Finite nonnegative evaluation inset in metres; zero is the frozen behavior."""
    value = float(value)
    if not math.isfinite(value) or value < 0.:
        raise ValueError('INVALID_EVAL_PLACEMENT_INSET')
    return value


MEASURED_DIRECTION_KINDS = ('body_slope', 'wheel_ends')
#: Settling plus raster-quantization slack when matching a measured support
#: rectangle to the placed box it bears (stack-margin-01 measured the nominal
#: versus settled band at about 20 mm). Too small stamps fewer patches and
#: fails closed downstream; misattribution is still barred by the XY rule.
DIRECTION_ATTRIBUTION_Z_SLACK_M = 0.03


def validated_direction(evidence):
    """Measured signed end-direction evidence in the stack-margin P1 wire shape.

    ``kind`` must name a measured evidence source; a rectangle symmetry angle
    is never a direction. Yaw is (-pi, pi], the uncertainty is the certified
    angular half-width below pi/2, confidence lives in [0, 1].
    """
    kind = evidence.get('kind')
    if kind not in MEASURED_DIRECTION_KINDS:
        raise ValueError('UNSUPPORTED_MEASURED_DIRECTION_KIND')
    yaw, uncertainty, confidence = (float(evidence['yaw_rad']),
                                    float(evidence['uncertainty_rad']),
                                    float(evidence['confidence']))
    if not math.isfinite(yaw) or not -math.pi < yaw <= math.pi:
        raise ValueError('DIRECTION_YAW_OUT_OF_RANGE')
    if not math.isfinite(uncertainty) or not 0. <= uncertainty < math.pi/2.:
        raise ValueError('DIRECTION_UNCERTAINTY_OUT_OF_RANGE')
    if not math.isfinite(confidence) or not 0. <= confidence <= 1.:
        raise ValueError('DIRECTION_CONFIDENCE_OUT_OF_RANGE')
    return dict(yaw_rad=yaw, kind=kind, uncertainty_rad=uncertainty,
                confidence=confidence)


def stamp_measured_directions(supports, placed, measured_directions, pitch=0.):
    """Split merged raster strips at one uniquely identified nominal top.

    A strip can cross a nominal boundary by a fraction of a cell. Its outer
    sliver is still observed and blocks lower surfaces, but bears no load.
    """
    if not measured_directions:
        return
    evidence = {key: validated_direction(value) for key, value in measured_directions.items()}
    edges = []
    for patch in supports:
        lo, hi = patch['lower'], patch['upper']
        matches = [item for item in placed
                   if abs(item['upper'][2] - patch['z_container']) <= DIRECTION_ATTRIBUTION_Z_SLACK_M
                   and all(lo[k] < item['upper'][k] and hi[k] > item['lower'][k] for k in (0, 1))]
        if len(matches) != 1 or matches[0]['id'] not in evidence:
            continue
        item = matches[0]
        if any(lo[k] < item['lower'][k] - pitch or hi[k] > item['upper'][k] + pitch
               for k in (0, 1)):
            continue
        lo, hi = lo.copy(), hi.copy()
        for k in (0, 1):
            if lo[k] < item['lower'][k]:
                end = hi.copy()
                end[k] = item['lower'][k]
                edges.append(dict(patch, lower=lo.copy(), upper=end, non_bearing=True))
                lo[k] = end[k]
            if hi[k] > item['upper'][k]:
                start = lo.copy()
                start[k] = item['upper'][k]
                edges.append(dict(patch, lower=start, upper=hi.copy(), non_bearing=True))
                hi[k] = start[k]
        patch.update(lower=lo, upper=hi, measured_direction=evidence[item['id']])
    supports.extend(edges)


def bearing_direction_body_frame(evidence_world, world_from_pick_box):
    """World-frame pick-time evidence as a body-frame direction.

    The body-frame yaw is a pose-independent property of the box, so the
    decision can compare it against any candidate placement yaw.
    """
    validated = validated_direction(evidence_world)
    rotation = world_from_pick_box[:3, :3]
    pick_yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    body_yaw = (validated['yaw_rad'] - pick_yaw + math.pi) % (2.*math.pi) - math.pi
    if body_yaw <= -math.pi:
        body_yaw = math.pi
    return dict(validated, yaw_rad=body_yaw)


def domain_bearing_direction(normal_world, box_quaternion_xyzw, box_wdh, run_m):
    """Measured end direction from the published top-domain fields, or None.

    Uses the frozen observed-suction domain's already-fitted plane normal
    and the box pose's long (width) axis with the shared perception
    determinacy gates; no new fitting. The domain wire does not publish
    the plane residual, so the uncertainty covers the end choice only
    (residual term zero) and ``confidence`` stays 0.0 because no quality
    metric is published. Indeterminate slope keeps stacking fail closed.
    """
    from luggage_perception.dynamic_top_surface import (
        DynamicTopConfig, signed_end_direction_from_top_plane)
    config = DynamicTopConfig()
    width, depth = float(box_wdh[0]), float(box_wdh[1])
    if width <= 0. or depth <= 0. or width / depth < config.aspect_yaw_threshold:
        return None
    rotation = Rotation.from_quat(tuple(float(q) for q in box_quaternion_xyzw)).as_matrix()
    yaw, kind, uncertainty = signed_end_direction_from_top_plane(
        np.asarray(normal_world, dtype=float), rotation[:, 0], run_m, 0., config)
    if kind == 'indeterminate':
        return None
    pose = np.eye(4)
    pose[:3, :3] = rotation
    return bearing_direction_body_frame(
        dict(yaw_rad=yaw, kind=kind, uncertainty_rad=uncertainty,
             confidence=0.), pose)


def placed_directions(records, surface, confirmation, min_support_ratio, *, bearing_policy='execute'):
    """Use only measured columns from this lease, including the V1 validity mask."""
    from luggage_perception.dynamic_top_surface import (
        BearingPolicy, DynamicTopConfig, bearing_from_top_samples, box_top_mask, measured_top_samples)
    bearing_policy = BearingPolicy(bearing_policy)
    if not records or ('elevation_stats_v1' not in confirmation
                       and confirmation.get('measured_top_z_container') is None):
        return {}
    pitch = float(surface['resolution_m'])
    try:
        points, variances = measured_top_samples(surface, confirmation)
    except (TypeError, ValueError):
        if 'elevation_stats_v1' in confirmation:
            return {}
        raise
    result = {}
    for record in records:
        dimensions = record.geometry.nominal_dimensions_wdh
        width, depth, _ = dimensions
        if width < DynamicTopConfig().aspect_yaw_threshold * depth:
            continue
        rotation = Rotation.from_quat(record.nominal_quaternion_xyzw).as_matrix()
        # A nominal-centred one-cell cut censors the low end of settled tops.
        mask = box_top_mask(points, record.nominal_translation, rotation, dimensions,
                            pitch, DIRECTION_ATTRIBUTION_Z_SLACK_M)
        if mask.sum() * pitch**2 < min_support_ratio * width * depth:
            continue
        direction = bearing_from_top_samples(
            points[mask], rotation[:, 0], pitch,
            variances=None if variances is None else variances[mask],
            footprint_area_m2=width * depth, min_support_ratio=min_support_ratio,
            bearing_policy=bearing_policy)
        if direction is not None:
            result[record.geometry.object_id] = direction
    return result


def placed_boxes(records):
    placed=[]
    for item in records:
        position,orientation=item.collision_pose
        collision=dict(pose=dict(translation=position,quaternion_xyzw=orientation),
                       dimensions=item.geometry.collision_dimensions_wdh,
                       version=item.geometry.version,digest=item.geometry.digest())
        centre,quat=item.nominal_translation,item.nominal_quaternion_xyzw
        half=np.abs(Rotation.from_quat(quat).as_matrix())@np.asarray(item.geometry.nominal_dimensions_wdh)/2.
        placed.append(dict(id=item.geometry.object_id,collision=collision,
                           lower=(np.asarray(centre)-half).tolist(),upper=(np.asarray(centre)+half).tolist()))
    return placed


def continuous_bearing_owners(placed, floor_z_container):
    """Wave 1 allows bearing on floor cargo and cargo directly above it.

    Layer IDs group current plane heights and can be renumbered as tops
    disappear. Use retained owners to exclude deeper or unverified chains.
    This only withholds direction authority. All native faces still block.
    """
    slack = DIRECTION_ATTRIBUTION_Z_SLACK_M
    floor = {b['id'] for b in placed if abs(b['lower'][2]-floor_z_container) <= slack}
    eligible = floor.copy()
    for box in placed:
        if box['id'] in floor:
            continue
        below = {other['id'] for other in placed if other is not box
                 and abs(other['upper'][2]-box['lower'][2]) <= slack
                 and all(box['lower'][i] < other['upper'][i] and other['lower'][i] < box['upper'][i]
                         for i in (0, 1))}
        if below and below <= floor:
            eligible.add(box['id'])
    return eligible


def continuous_model(confirmed, volume, surface, verifier, min_support_ratio, support_thresholds,
                     *, bearing_policy='execute'):
    """Adapt one verified observer lease, shared by the wire and bound predicate."""
    from luggage_mapping.surface import require_elevation_binding
    from luggage_description.container_geometry import normalize_descriptor
    from luggage_packing.continuous_support import (
        ContinuousPlaneContact, SupportThresholds, physical_patches)
    if (not getattr(volume, 'elevation_evidence_digest', '') or not surface.get('elevation_stats_v1')
            or volume.elevation_evidence_digest != surface.get('elevation_evidence_digest')
            or surface.get('observer_source') != asdict(volume.source)):
        raise ValueError('VERIFIED_ELEVATION_REQUIRED')
    record = confirmed.record()
    metadata = confirmed.confirmation()
    require_elevation_binding(record, metadata, volume)
    if metadata['elevation_stats_v1'] != surface['elevation_stats_v1']:
        raise ValueError('SUPPORT_SNAPSHOT_MISMATCH')
    thresholds = SupportThresholds(**support_thresholds)
    records = verifier.cargo.records
    directions = placed_directions(records, record, surface, min_support_ratio,
                                   bearing_policy=bearing_policy)
    hull = normalize_descriptor(surface['geometry_descriptor'])
    placed = placed_boxes(records)
    owners = continuous_bearing_owners(placed, hull.floor_z)
    directions = {key: value for key, value in directions.items() if key in owners}
    patches = list(floor_contacts(record, volume, hull))
    patches.extend(physical_patches(dict(record, elevation_stats_v1=metadata['elevation_stats_v1']),
                                   volume, placed, directions, thresholds,
                                   rectangles, DIRECTION_ATTRIBUTION_Z_SLACK_M))
    model = ContinuousPlaneContact(surface, clearance=verifier.clearance_levels,
                                   patches=patches, thresholds=thresholds,
                                   min_support_ratio=checked_ratio('min_support_ratio', min_support_ratio))
    # Phase belongs to this extraction, never to the shared elevation or policy digest.
    model.bearing_policy = bearing_policy
    return model


def observed_geometry(config, snapshot, raw_scene, *, min_support_ratio=MIN_SUPPORT_RATIO,
                      eval_placement_inset_m=0., support_policy='native_horizontal_contact_v1',
                      support_thresholds=None, support_model=None, bearing_policy='execute'):
    from luggage_description.scene_tf_config_utils import world_transform
    from luggage_description.container_geometry import descriptor_from_scene_config,require_horizontal_rotation
    from luggage_packing.cargo_constraints import CargoConstraints
    from luggage_mapping.snapshot import require_surface_volume_binding
    from luggage_packing.placement_volume_query import evidence_from_volume
    from luggage_planning.placement_prior.cargo_scene import compose_cargo
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message
    from luggage_planning.placement_prior.contracts import Transform
    from luggage_planning.joint_operation.aperture_geometry import ApertureGeometry
    xyz,rpy=world_transform(config,'container_link');require_horizontal_rotation(rpy)
    transform=np.eye(4);transform[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix();transform[:3,3]=xyz
    hull=descriptor_from_scene_config(config);volume=snapshot.volume
    require_surface_volume_binding(snapshot.surface,volume)
    if volume.source!=snapshot.source:
        raise ValueError('CARGO_SNAPSHOT_SOURCE_MISMATCH')
    surface=snapshot.surface.record();r=float(surface['resolution_m']);origin=surface['origin_xy_container']
    from luggage_packing.continuous_support import CONTINUOUS, support_settings
    settings = support_settings(support_policy, support_thresholds)
    if support_policy == CONTINUOUS:
        if support_model is None:
            from luggage_planning.placement_prior.requests import _placement_surface
            from luggage_packing.placement_volume_query import KnownFreeVolume
            support_model = continuous_model(snapshot.surface, volume, _placement_surface(snapshot.surface)[0],
                KnownFreeVolume(evidence_from_volume(volume)), min_support_ratio, settings['support_thresholds'],
                bearing_policy=bearing_policy)
        if (support_model.digest != volume.elevation_evidence_digest
                or getattr(support_model, 'bearing_policy', 'execute') != bearing_policy
                or support_model.surface['observer_source'] != asdict(snapshot.source)
                or asdict(support_model.thresholds) != settings['support_thresholds']
                or support_model.min_support_ratio != min_support_ratio):
            raise ValueError('SUPPORT_SNAPSHOT_MISMATCH')
    elif support_model is not None:
        raise ValueError('INVALID_SUPPORT_POLICY')
    else:
        calibrated = (snapshot.source.producer == 'observer' and
                      snapshot.surface.confirmation().get('lidar_floor_range_error_m'))
        admitted = ('occupied',) if calibrated else ('free', 'occupied')
        values=[]
        for heights,states,confidence in zip(surface['surface_z_container'],surface['state'],surface['confidence']):
            values.append([float(h) if h is not None and math.isfinite(h) and state in admitted and source=='sensor' else None
                           for h,state,source in zip(heights,states,confidence)])
        supports=[dict(lower=[origin[0]+x0*r,origin[1]+y0*r,z],upper=[origin[0]+x1*r,origin[1]+y1*r,z],
                       z_container=z,observed=True,authority=snapshot.source.content_sha256)
                  for x0,x1,y0,y1,z in rectangles(values)]
        if calibrated:
            supports.extend(floor_contacts(surface, volume, hull))
    # Unknown/inactive cells inside the declared hull remain blockers. Run-length
    # encoding is exact and is not a geometric inference or a prior-free claim.
    nx,ny,nz=volume.dimensions_xyz;vr=volume.resolution_m;vo=np.asarray(volume.origin_container)
    cargo=CargoConstraints(volume.cargo_geometry_json)
    scene=deserialize_message(raw_scene,PlanningScene)
    ids=[obj.id for obj in scene.world.collision_objects]
    if len(set(ids))!=len(ids):
        raise ValueError('DUPLICATE_WORLD_OBJECT_ID')
    compose_cargo(scene,volume,Transform(tuple(xyz),tuple(Rotation.from_matrix(transform[:3,:3]).as_quat())))
    evidence=evidence_from_volume(volume)
    states=cargo.sensor_states(evidence).reshape(nz,ny,nx)
    active=np.asarray(volume.active,dtype=bool).reshape(nz,ny,nx)
    blocked=[]
    for iz in range(nz):
        # Keep occupied and unknown runs distinct for metric contact tolerance.
        mask = np.where(active[iz] & (states[iz] == 2), 2,
                        np.where(active[iz] & (states[iz] == 1), None, 0)).tolist()
        for y0,y1,x0,x1,state in rectangles(mask):
            low=vo+np.array([x0,y0,iz])*vr;high=vo+np.array([x1,y1,iz+1])*vr
            blocked.append(dict(lower=low.tolist(),upper=high.tolist(),state=state))
    placed = placed_boxes(cargo.records)
    if support_model is not None:
        supports = list(support_model.patches)
    elif placed:
        directions = placed_directions(cargo.records, surface, snapshot.surface.confirmation(),
                                       min_support_ratio, bearing_policy=bearing_policy)
        stamp_measured_directions(supports, placed, directions, r)
    planes=[]
    if hull.chamfer is not None:
        c=hull.chamfer
        if c.side!='positive_y':raise ValueError('UNSUPPORTED_CHAMFER_SIDE')
        slope=(c.wall_y-c.floor_y)/(c.wall_z-hull.floor_z)
        planes.append(dict(normal=[0.,1.,-slope],offset=c.floor_y-slope*hull.floor_z))
    aperture=ApertureGeometry.from_scene(config);opening=np.eye(4);opening[:3,:3]=aperture.axes;opening[:3,3]=aperture.origin
    from luggage_packing.placement_solver import _default_params,_resolved_hull_margin
    safety=_default_params()
    result=dict(identity=snapshot.source.content_sha256,frame='container_absolute',
        world_from_container=pose(transform),hull=dict(lower=[-hull.half_x,-hull.half_y,hull.floor_z],
        upper=[hull.half_x,hull.half_y,hull.ceiling_z]),hull_planes=planes,supports=supports,blocked=blocked,placed=placed,
        opening_center_z=float(aperture.origin[2]),surface_pitch_m=r,surface_origin_xy=list(origin),
        min_support_ratio=checked_ratio('min_support_ratio', min_support_ratio),
        hull_margin_m=_resolved_hull_margin(safety,r),top_clearance_m=safety['clearance_margin'],
        eval_placement_inset_m=checked_inset(eval_placement_inset_m))
    if support_model is not None:
        result.update(**settings, elevation_evidence_digest=support_model.digest)
    if placed:
        result['cargo_scene_sha256']=sha256(raw_scene)
        if 'observer_source' in evidence:
            levels = cargo.clearance_levels(evidence, states)
            if levels is not None:
                eligible = ((np.asarray(surface['state']) == 'free') &
                            (np.asarray(surface['confidence']) == 'verified_geometry') & (levels > 0))
                clearance = []
                for x0,x1,y0,y1,k in rectangles(np.where(eligible, levels, None).tolist()):
                    z = vo[2] + k*vr
                    clearance.append(dict(lower=[origin[0]+x0*r,origin[1]+y0*r,z],
                                          upper=[origin[0]+x1*r,origin[1]+y1*r,z],
                                          authority=snapshot.source.content_sha256))
                if clearance:
                    result['clearance_columns'] = clearance
    return result,dict(container_from_opening=pose(opening),lower_uv=aperture.lower.tolist(),upper_uv=aperture.upper.tolist())


class ContactProposalTimeout(TimeoutError):
    """The proposal RPC has no usable response. Preserve its exact input."""

    def __init__(self, request, reason):
        super().__init__(reason)
        self.request = request


def box_dto(fixture,core,*,deadline,timings=None,bearing_direction_world=None):
    from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
    from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
    began=time.monotonic()
    domain=fixture['context'].domain;context=fixture['context'];record=asdict(domain);record.pop('support')
    request = dict(operation='contact_proposals', domain=record)
    try:
        proposals = core.call(request, deadline=deadline)['queries']
        proposals_done = time.monotonic()
        if proposals_done >= deadline:
            raise TimeoutError('LATE_PROPOSAL_RESPONSE')
    except TimeoutError as exc:
        elapsed = time.monotonic() - began
        if timings is not None:
            timings.update(proposals_s=elapsed, elapsed_s=elapsed, quality_s=0., binding_s=0.,
                           proposal_count=None, evaluated_count=0, accepted_count=0,
                           status='CONTACT_PROPOSAL_TIMEOUT')
        raise ContactProposalTimeout(request, str(exc)) from exc
    pick=np.eye(4);pick[:3,:3]=Rotation.from_quat(domain.box_quaternion_xyzw).as_matrix();pick[:3,3]=domain.box_xyz_world
    limits=load_attachment_geometry_policy(fixture['launch']['resolved'].get('attachment_geometry_config',''))
    contacts=[];receipts=[];quality_s=0.;binding_s=0.
    for query in proposals:
        if time.monotonic()>=deadline:break
        quality_start=time.monotonic()
        quality=context.evaluate(tuple(query['center_uv_top_m']),query['yaw_rad'],deadline=deadline,max_refinements=3)
        quality_s+=time.monotonic()-quality_start
        binding_start=time.monotonic()
        receipts.append(asdict(quality))
        if not quality.accepted:
            binding_s+=time.monotonic()-binding_start
            continue
        if quality.evidence_sha256!=quality.evidence_digest():raise ValueError('QUALITY_RECEIPT_SHA_MISMATCH')
        world_tool=np.asarray(quality.world_from_contact_frame).reshape(4,4)
        binding=np.linalg.inv(pick)@world_tool;inverse=np.linalg.inv(binding)
        envelope=freeze_geometry(domain.box_wdh,tuple(inverse[:3,3]),tuple(Rotation.from_matrix(inverse[:3,:3]).as_quat()),limits).conservative
        tool_box=np.eye(4);tool_box[:3,:3]=Rotation.from_quat(envelope.t_tcp_box_quaternion_xyzw).as_matrix();tool_box[:3,3]=envelope.t_tcp_box_translation
        contacts.append(dict(offset_box_m=binding[:3,3].tolist(),box_from_tool=pose(binding),
                             observation_id=quality.evidence_sha256,collision_dimensions_wdh=list(envelope.dimensions_wdh),
                             tool_from_collision_box=pose(tool_box),
                             **departure_fields(envelope)))
        binding_s+=time.monotonic()-binding_start
    if timings is not None:
        timings.update(proposals_s=proposals_done-began,quality_s=quality_s,binding_s=binding_s,
                       proposal_count=len(proposals),evaluated_count=len(receipts),accepted_count=len(contacts),
                       elapsed_s=time.monotonic()-began)
    # The owned pickup object is identified by the archived input's association,
    # never by deleting every object with a pickup-looking prefix.
    from luggage_planning.motion.planning_scene_client import BOX_OBJECT_ID
    box=dict(id=domain.instance_id,pickup_object_id=BOX_OBJECT_ID,dimensions_wdh=list(domain.box_wdh),
             world_from_pick_box=pose(pick),contacts=contacts)
    if bearing_direction_world is not None:
        box['bearing_direction']=bearing_direction_body_frame(bearing_direction_world,pick)
    return box,receipts
