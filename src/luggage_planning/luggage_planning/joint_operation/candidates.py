"""Build exact joint-operation candidates from observed directed contacts.

Target hints select where to ask perception, never where to command a wrist.
Only the returned actual contact pose defines G and the frozen payload.
"""
from dataclasses import dataclass, field
import hashlib
import math

import numpy as np

from luggage_perception.observed_contact_footprint import (
    check_observed_contact_footprint, project_contact_footprint,
)
from luggage_planning.joint_operation.contact_binding import ContactBindingCache, derive_contact_geometry
from luggage_planning.joint_operation.contact_observation import contact_matrix as _contact_matrix, unresolved_probe
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
from luggage_description.frame_transforms import rotate_vector
from luggage_planning.place.waypoint_generator import (
    DEFAULT_PLACE_CLEARANCE_Z, EXIT_EXTRA_LIFT_M, PLACE_RELEASE_GAP_M, corridor_clearance,
)
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry


@dataclass(frozen=True)
class ContactProposal:
    query_id: str
    center_uv_top_m: tuple
    yaw_rad: float
    checked_centres: int
    reason: str
    unresolved_probe: object = None

    def to_message(self):
        from luggage_msgs.msg import DirectedSuctionQueryV2
        if self.reason != 'OBSERVED_FOOTPRINT_PROPOSAL':
            raise ValueError('complete geometric proposal required')
        return DirectedSuctionQueryV2(query_id=self.query_id,
            center_uv_top_m=list(self.center_uv_top_m),yaw_rad=self.yaw_rad)


def centered_ranking_geometry(domain, limits):
    """Ranking proposal with the observed normal; never suction permission.

    The eventual offset and full footprint still come from perception's directed
    contact evaluation. Tiny measured tilt must not be replaced by a perfect
    vertical relation when proposing the existing conservative envelope.
    """
    box = Transform(domain.box_xyz_world, domain.box_quaternion_xyzw)
    uv = np.asarray((domain.u_axis_world, domain.v_axis_world)) @ np.asarray(domain.box_xyz_world)
    contact = Transform.from_matrix(_contact_matrix(domain, uv, 0.))
    tool_box = box.inverse().compose(contact).inverse()
    return freeze_geometry(domain.box_wdh,tool_box.translation,tool_box.quaternion_xyzw,limits)


def propose_contact(domain, model, *, query_id, world_from_place_box,
                    desired_world_from_tool, max_center_checks, search_cache=None, stop_requested=None):
    """Return the original target-guided primary proposal."""
    return _propose_contact(domain,model,query_id=query_id,
        world_from_place_box=world_from_place_box,desired_world_from_tool=desired_world_from_tool,
        max_center_checks=max_center_checks,search_cache=search_cache,stop_requested=stop_requested)


def propose_contacts(domain, model, *, query_id, world_from_place_box,
                     desired_world_from_tool, max_center_checks, max_proposals, search_cache=None,
                     stop_requested=None, depth_up=False):
    """Lazily try distinct observed contacts under one geometric work budget.

    The primary retains the target hint. Alternatives maximize separation from
    selected centres using only the measured grid; separation is a search order,
    not a permitted offset, error bound or substitute for full-footprint quality.
    A stopped scan yields CONTACT_SEARCH_INTERRUPTED and retains its cursor.
    Resume this same iterator when the caller's phase is active again; checked
    counts on progress and final results are deltas, never cumulative duplicates.
    """
    if type(max_center_checks) is not int or not 1 <= max_center_checks <= 4096:
        raise ValueError('bounded geometric centre checks required')
    if type(max_proposals) is not int or not 1 <= max_proposals <= 4:
        raise ValueError('one to four directed contact proposals required')
    previous,checked = [],0
    for index in range(max_proposals):
        remaining = max_center_checks-checked
        if remaining <= 0:return
        proposals = _scan_contact(domain,model,query_id=query_id+':'+str(index),
            world_from_place_box=world_from_place_box,desired_world_from_tool=desired_world_from_tool,
            max_center_checks=remaining,previous_centres=previous,search_cache=search_cache,
            stop_requested=stop_requested, depth_up=depth_up)
        for proposal in proposals:
            checked += proposal.checked_centres
            yield proposal
            if proposal.reason == 'CONTACT_SEARCH_INTERRUPTED':
                continue
            if proposal.reason != 'OBSERVED_FOOTPRINT_PROPOSAL':return
            previous.append(proposal.center_uv_top_m)


def group_placement_positions(placements):
    """Preserve position priority; try its already-admitted headings together.

    Exact coordinates are keys. No snapping, yaw synthesis or geometry admission
    happens here, and the original PlacementCandidate/Transform objects survive.
    """
    positions = {}
    for placement in placements:
        positions.setdefault(placement.container_from_box.translation,[]).append(placement)
    return tuple(placement for group in positions.values() for placement in group)


def _propose_contact(domain, model, *, query_id, world_from_place_box,
                     desired_world_from_tool, max_center_checks, previous_centres=(), search_cache=None,
                     stop_requested=None):
    """One-shot compatibility: an interruption returns without retaining work."""
    return next(_scan_contact(domain,model,query_id=query_id,
        world_from_place_box=world_from_place_box,desired_world_from_tool=desired_world_from_tool,
        max_center_checks=max_center_checks,previous_centres=previous_centres,
        search_cache=search_cache,stop_requested=stop_requested))


def _scan_contact(domain, model, *, query_id, world_from_place_box,
                  desired_world_from_tool, max_center_checks, previous_centres=(), search_cache=None,
                  stop_requested=None, depth_up=False):
    """Back-project a target-side tool hint into an actual observed pick face.

    max_center_checks bounds geometric work, not permitted missing depth.
    No quality score or IK permission is fabricated, including on success.
    Pauses retain ordered centres, position and the best unresolved probe.
    Each yield reports newly checked centres only; summing progress and the
    final proposal preserves the original logical budget without double count.
    """
    if (not query_id or type(max_center_checks) is not int or not 1 <= max_center_checks <= 4096
            or type(world_from_place_box) is not Transform or type(desired_world_from_tool) is not Transform):
        raise ValueError('explicit target/hint and bounded centre search required')
    world_pick_box = Transform(domain.box_xyz_world,domain.box_quaternion_xyzw)
    predicted_pick_tool = world_pick_box.compose(world_from_place_box.inverse()).compose(desired_world_from_tool)
    basis = np.asarray((domain.u_axis_world,domain.v_axis_world))
    desired_uv = basis @ predicted_pick_tool.translation
    direction = basis @ np.asarray(_rotation_x(predicted_pick_tool))
    if depth_up and np.linalg.norm(direction) <= 1e-12:
        # X can map onto the pick normal. Recover its tangent from Y = -normal cross X.
        tangent_y = rotate_vector(predicted_pick_tool.quaternion_xyzw, (0., 1., 0.))
        direction = basis @ np.cross(domain.normal_world, tangent_y)
    if np.linalg.norm(direction) <= 1e-12:
        yield ContactProposal(query_id,(),0.,0,'TOOL_HINT_DIRECTION_DEGENERATE')
        return
    yaw = math.atan2(direction[1],direction[0])
    while stop_requested is not None and stop_requested():
        yield ContactProposal(query_id,(),yaw,0,'CONTACT_SEARCH_INTERRUPTED')
    # Relative footprint extents in the observed plane. This includes the
    # configured physical margin, not any fitted or inferred missing support.
    geometry = search_cache.bind(domain,model,yaw) if search_cache is not None else None
    vertices = (geometry.vertices if geometry is not None else
        project_contact_footprint(domain,model,_contact_matrix(domain,(0.,0.),yaw)))
    if vertices is None:
        yield ContactProposal(query_id,(),yaw,0,'FOOTPRINT_PROJECTION_DEGENERATE')
        return
    lower = (geometry.lower if geometry is not None else
        np.asarray(domain.origin_uv_top_m)-vertices.min(axis=0))
    upper = (geometry.upper if geometry is not None else
        np.asarray(domain.origin_uv_top_m)+np.asarray(domain.shape)*domain.cell_size_m-vertices.max(axis=0))
    if np.any(lower > upper):
        center = np.asarray(domain.origin_uv_top_m)+np.asarray(domain.shape)*domain.cell_size_m/2
        probe = unresolved_probe(domain,model,query_id,center,yaw,vertices+center)
        yield ContactProposal(query_id,(),yaw,0,'FOOTPRINT_LARGER_THAN_OBSERVED_GRID',probe)
        return
    preferred = np.clip(desired_uv,lower,upper)
    # Do not spend the bounded containment budget on centres whose physical
    # footprint cannot fit even the observed grid bounds. The exact observed
    # cell gate below still rejects holes and irregular boundaries.
    if geometry is not None:
        uv = geometry.centres
    else:
        centres = np.argwhere(domain.cells())
        uv = np.asarray(domain.origin_uv_top_m)+(centres+.5)*domain.cell_size_m
        uv = uv[np.all((uv >= lower) & (uv <= upper), axis=1)]
    if previous_centres:
        separation = np.min(np.sum((uv[:,None,:]-np.asarray(previous_centres))**2,axis=2),axis=1)
        uv,separation = uv[separation>0],separation[separation>0]
        distance = -separation  # Farthest first; no physical threshold added.
    else:
        distance = np.sum((uv-desired_uv)**2,axis=1)
    count = min(len(uv),max_center_checks)
    if count:
        nearest = np.argpartition(distance,count-1)[:count]
        nearest = nearest[np.argsort(distance[nearest],kind='stable')]
        proposals = list(uv[nearest]) if previous_centres else [preferred]+list(uv[nearest])
    else:
        proposals = [] if previous_centres else [preferred]
    checked = 0
    reported = 0
    best = None
    for point in proposals[:max_center_checks]:
        while stop_requested is not None and stop_requested():
            yield ContactProposal(query_id,(),yaw,checked-reported,'CONTACT_SEARCH_INTERRUPTED')
            reported = checked
        checked += 1
        coverage = (geometry.coverage(point) if geometry is not None else
            check_observed_contact_footprint(domain,model,_contact_matrix(domain,point,yaw)))
        if coverage.contained:
            yield ContactProposal(query_id,tuple(float(v) for v in point),yaw,checked-reported,
                                  'OBSERVED_FOOTPRINT_PROPOSAL')
            return
        if coverage.invalid_cell_count and (best is None or coverage.invalid_cell_count < best[0]):
            best = (coverage.invalid_cell_count,point)
    probe = (unresolved_probe(domain,model,query_id,best[1],yaw,vertices+best[1])
             if best is not None else None)
    yield ContactProposal(query_id,(),yaw,checked-reported,'CONTACT_CENTRE_SEARCH_INCOMPLETE',probe)


def _rotation_x(transform):
    from luggage_description.frame_transforms import rotate_vector
    return rotate_vector(transform.quaternion_xyzw,(1.,0.,0.))


def admit_pickup_association(snapshot, domain, pickup_object_id):
    """Absent private target is OK; never erase an unrelated same-ID obstacle."""
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from rclpy.serialization import deserialize_message
    from shape_msgs.msg import SolidPrimitive
    if not pickup_object_id or not pickup_object_id.strip():
        raise ValueError('explicit pickup object identity required')
    scene = deserialize_message(snapshot.scene_cdr,PlanningScene)
    objects = [obj for obj in scene.world.collision_objects if obj.id == pickup_object_id]
    if len(objects) > 1:
        raise ValueError('PICKUP_OBJECT_ASSOCIATION_CONFLICT')
    if not objects:
        return
    obj = objects[0]
    if (obj.header.frame_id != 'world' or obj.operation != CollisionObject.ADD
            or len(obj.primitives) != 1 or len(obj.primitive_poses) != 1
            or obj.primitives[0].type != SolidPrimitive.BOX or obj.meshes or obj.mesh_poses
            or obj.planes or obj.plane_poses or obj.subframe_names or obj.subframe_poses
            or len(obj.primitives[0].dimensions) != 3):
        raise ValueError('PICKUP_OBJECT_ASSOCIATION_CONFLICT')
    pose = obj.primitive_poses[0]
    actual = Transform((pose.position.x,pose.position.y,pose.position.z),
        (pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w))
    if (not np.allclose(obj.primitives[0].dimensions,domain.box_wdh,atol=1e-8,rtol=0)
            or not np.allclose(actual.translation,domain.box_xyz_world,atol=1e-8,rtol=0)
            or abs(sum(a*b for a,b in zip(actual.quaternion_xyzw,domain.box_quaternion_xyzw))) < 1.-1e-12):
        raise ValueError('PICKUP_OBJECT_ASSOCIATION_CONFLICT')


def bind_candidate_geometry(snapshot, domain, contact, placement, limits, *,
                          pickup_object_id, observation_id, rank,
                          pick_clearances=None, corridor_surface_max=None,
                          pick_entry_seeds=(), place_entry_seeds=()):
    """Standalone binding with pickup ownership validation on every call.

    The nominal placement is only a proposal. Its actual bound envelope still
    requires admission before scene materialization and native motion checks.
    Production uses CandidateBindingContext to validate its immutable inputs once.
    """
    if type(placement) is not PlacementCandidate:
        raise ValueError('exact admitted placement required')
    admit_pickup_association(snapshot,domain,pickup_object_id)
    return _bind_associated_geometry(snapshot, domain, contact, placement, limits,
        pickup_object_id=pickup_object_id, observation_id=observation_id, rank=rank,
        pick_clearances=pick_clearances, corridor_surface_max=corridor_surface_max,
        pick_entry_seeds=pick_entry_seeds, place_entry_seeds=place_entry_seeds)


@dataclass(frozen=True)
class CandidateBindingContext:
    """One request's validated immutable scene/domain/pickup association.

    No scene object is cached or shared with native consumers. A new snapshot or
    observed domain requires a new context and revalidation. Callers cannot pass
    an unchecked flag into binding; this constructor owns the association check.
    """
    snapshot: object
    domain: object
    limits: object
    pickup_object_id: str
    observation_id: str
    _contact_bindings: object = field(init=False, compare=False, repr=False)

    def __post_init__(self):
        from luggage_perception.observed_suction_domain import ObservedSuctionDomain
        from luggage_planning.placement_prior.contracts import Snapshot
        if type(self.snapshot) is not Snapshot or type(self.domain) is not ObservedSuctionDomain:
            raise ValueError('immutable pinned binding inputs required')
        admit_pickup_association(self.snapshot, self.domain, self.pickup_object_id)
        object.__setattr__(self, "_contact_bindings", ContactBindingCache(
            self.domain, self.limits, self.observation_id))

    def for_contact(self, contact, *, rank, pick_clearances=None):
        """Pin validated parts for one active contact generator's lifetime."""
        prepared = self._contact_bindings.get(contact, rank, pick_clearances)
        return _ContactBinding(self, contact, prepared)

    def bind(self, contact, placement, *, rank, pick_clearances=None, vertical=None,
             corridor_surface_max=None, pick_entry_seeds=(), place_entry_seeds=()):
        if type(placement) is not PlacementCandidate:
            raise ValueError('exact admitted placement required')
        return self.for_contact(contact, rank=rank, pick_clearances=pick_clearances).bind(
            placement, corridor_surface_max=corridor_surface_max, vertical=vertical,
            pick_entry_seeds=pick_entry_seeds, place_entry_seeds=place_entry_seeds)

    def contact_cache_stats(self):
        return self._contact_bindings.stats()

    def duplicate_key(self, contact, placement, *, rank):
        if type(placement) is not PlacementCandidate:
            raise ValueError('exact admitted placement required')
        return self.for_contact(contact, rank=rank).duplicate_key(placement)


@dataclass(frozen=True)
class _ContactBinding:
    """A generator-owned validated reference; no lookup/derivation per target.

    The request retains no registry of these handles. Closing a contact cursor
    releases its handle even when the small opportunistic cache has evicted it.
    This object proposes bound geometry; it never authorizes motion.
    """
    owner: CandidateBindingContext
    contact: object
    prepared: object

    def bind(self, placement, *, corridor_surface_max=None, vertical=None, depth_up=False,
             pick_entry_seeds=(), place_entry_seeds=()):
        if type(placement) is not PlacementCandidate:
            raise ValueError('exact admitted placement required')
        return _bind_contact_geometry(self.owner.snapshot, self.owner.domain,
            self.contact, placement, self.prepared, pickup_object_id=self.owner.pickup_object_id, vertical=vertical,
            corridor_surface_max=corridor_surface_max, pick_entry_seeds=pick_entry_seeds,
            place_entry_seeds=place_entry_seeds, depth_up=depth_up)

    def duplicate_key(self, placement):
        if type(placement) is not PlacementCandidate:
            raise ValueError('exact admitted placement required')
        return (self.prepared.geometry_digest, self.contact.quality.evidence_sha256,
                placement.container_from_box)


def _bind_associated_geometry(snapshot, domain, contact, placement, limits, *,
        pickup_object_id, observation_id, rank, pick_clearances,
        corridor_surface_max, pick_entry_seeds, place_entry_seeds):
    if type(placement) is not PlacementCandidate:
        raise ValueError('exact admitted placement required')
    prepared = derive_contact_geometry(domain, contact, limits, observation_id, rank, pick_clearances)
    return _bind_contact_geometry(snapshot, domain, contact, placement, prepared,
        pickup_object_id=pickup_object_id, corridor_surface_max=corridor_surface_max,
        pick_entry_seeds=pick_entry_seeds, place_entry_seeds=place_entry_seeds)


def _bind_contact_geometry(snapshot, domain, contact, placement, prepared, *, vertical=None, depth_up=False,
        pickup_object_id, corridor_surface_max, pick_entry_seeds, place_entry_seeds):
    grasp, geometry, pick_box = prepared.grasp, prepared.geometry, prepared.pick_box
    from luggage_planning.joint_operation.place_targets import placement_waypoints
    settled,released,release_tool,entry,retreat = placement_waypoints(
        snapshot.world_from_container,placement.container_from_box,grasp.box_from_tcp,
        measured_height=domain.box_wdh[1 if depth_up else 2], depth_up=depth_up,
        corridor_surface_max=corridor_surface_max, vertical=vertical)
    material = (snapshot.identity,placement,contact.quality.evidence_sha256,prepared.geometry_digest,
                grasp.pick_references,entry,retreat,pickup_object_id)
    if vertical is not None:
        material += (vertical,)
    identifier = placement.slot_id+':'+contact.query_id+':'+hashlib.sha256(repr(material).encode()).hexdigest()[:16]
    from luggage_planning.joint_operation.candidate_geometry import BoundCandidateGeometry
    return BoundCandidateGeometry(identifier,pick_box,contact.world_from_contact,released,release_tool,settled,
        geometry,grasp.pick_references[0],grasp.pick_references[3],entry,retreat,
        pick_entry_seeds,place_entry_seeds)


def candidate_for_contact(snapshot, domain, contact, placement, limits, **kwargs):
    """Standalone composition; production preparation admits geometry first."""
    from luggage_planning.joint_operation.candidate_geometry import materialize_candidate
    bound = bind_candidate_geometry(snapshot, domain, contact, placement, limits, **kwargs)
    return materialize_candidate(snapshot, bound, pickup_object_id=kwargs['pickup_object_id'])
