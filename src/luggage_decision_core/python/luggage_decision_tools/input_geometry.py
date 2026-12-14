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


def geometry_dto(fixture):
    from luggage_description.scene_tf_config_utils import load_scene_tf_config
    return observed_geometry(load_scene_tf_config(fixture['launch']['resolved']['scene_tf_config']),
                             fixture['snapshot'], fixture['raw_scene'])


def observed_geometry(config, snapshot, raw_scene):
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
    values=[]
    for heights,states,confidence in zip(surface['surface_z_container'],surface['state'],surface['confidence']):
        values.append([float(h) if h is not None and math.isfinite(h) and state in ('free','occupied') and source=='sensor' else None
                       for h,state,source in zip(heights,states,confidence)])
    supports=[dict(lower=[origin[0]+x0*r,origin[1]+y0*r,z],upper=[origin[0]+x1*r,origin[1]+y1*r,z],
                   z_container=z,observed=True,authority=snapshot.source.content_sha256)
              for x0,x1,y0,y1,z in rectangles(values)]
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
        mask=np.where((states[iz]!=1)|~active[iz],True,None).tolist()
        for y0,y1,x0,x1,_ in rectangles(mask):
            low=vo+np.array([x0,y0,iz])*vr;high=vo+np.array([x1,y1,iz+1])*vr
            blocked.append(dict(lower=low.tolist(),upper=high.tolist()))
    placed=[]
    for item in cargo.records:
        position,orientation=item.collision_pose
        collision=dict(pose=dict(translation=position,quaternion_xyzw=orientation),
                       dimensions=item.geometry.collision_dimensions_wdh,
                       version=item.geometry.version,digest=item.geometry.digest())
        centre,quat=item.nominal_translation,item.nominal_quaternion_xyzw
        half=np.abs(Rotation.from_quat(quat).as_matrix())@np.asarray(item.geometry.nominal_dimensions_wdh)/2.
        placed.append(dict(id=item.geometry.object_id,collision=collision,
                           lower=(np.asarray(centre)-half).tolist(),upper=(np.asarray(centre)+half).tolist()))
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
        min_support_ratio=safety['min_support_ratio'],
        hull_margin_m=_resolved_hull_margin(safety,r),top_clearance_m=safety['clearance_margin'])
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


def box_dto(fixture,core,*,deadline,timings=None):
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
                             tool_from_collision_box=pose(tool_box)))
        binding_s+=time.monotonic()-binding_start
    if timings is not None:
        timings.update(proposals_s=proposals_done-began,quality_s=quality_s,binding_s=binding_s,
                       proposal_count=len(proposals),evaluated_count=len(receipts),accepted_count=len(contacts),
                       elapsed_s=time.monotonic()-began)
    # The owned pickup object is identified by the archived input's association,
    # never by deleting every object with a pickup-looking prefix.
    from luggage_planning.motion.planning_scene_client import BOX_OBJECT_ID
    return dict(id=domain.instance_id,pickup_object_id=BOX_OBJECT_ID,dimensions_wdh=list(domain.box_wdh),
                world_from_pick_box=pose(pick),contacts=contacts),receipts
