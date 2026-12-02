"""Measured candidate geometry before expensive phase-scene materialization.

This type can be consumed by placement admission, never by the native planner.
Only materialization produces its required OperationCandidate with private scenes.
"""
from dataclasses import dataclass, fields

from luggage_planning.joint_operation.planner import OperationCandidate
from luggage_planning.joint_operation.scenes import build_operation_scenes
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.planning_contract.attachment_geometry import AttachmentGeometry


@dataclass(frozen=True)
class BoundCandidateGeometry:
    candidate_id: str
    world_from_pick_box: Transform
    world_from_pick_tool: Transform
    world_from_release_box: Transform
    world_from_release_tool: Transform
    world_from_settled_box: Transform
    predicted_attachment: AttachmentGeometry
    pick_approach: Transform
    pick_lift: Transform
    place_entry: Transform
    place_retreat: Transform
    pick_entry_seeds: tuple = ()
    place_entry_seeds: tuple = ()


def materialize_candidate(snapshot, bound, *, pickup_object_id):
    """Keep full private scene ownership after geometric admission succeeds."""
    if type(bound) is not BoundCandidateGeometry:
        raise ValueError('BOUND_CANDIDATE_GEOMETRY_REQUIRED')
    scenes = build_operation_scenes(snapshot, pickup_object_id=pickup_object_id,
        geometry=bound.predicted_attachment, world_from_pick_box=bound.world_from_pick_box,
        world_from_settled_box=bound.world_from_settled_box)
    return OperationCandidate(scenes=scenes,
        **{field.name: getattr(bound, field.name) for field in fields(bound)})
