"""Representation boundaries required before adopting partial search witnesses."""
from dataclasses import FrozenInstanceError, replace
import hashlib

import pytest

from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.joint_operation.orientations import (
    OrientationId, allowed_orientations, oriented_dimensions,
)
from luggage_planning.joint_operation.search_types import (
    LocalBranchWitness, PlacementProposal, ResultState, SearchContext, WorkResult,
)
from luggage_planning.placement_prior.contracts import Transform
from test_joint_operation_planner import fixture, joints
from test_joint_operation_scenes import baseline


def test_six_distinct_sizes_do_not_grant_unsupported_flip_operation():
    assert {oriented_dimensions((2., 3., 5.), orientation) for orientation in OrientationId} == {
        (2., 3., 5.), (3., 2., 5.), (2., 5., 3.),
        (5., 2., 3.), (3., 5., 2.), (5., 3., 2.)}
    assert allowed_orientations(('dwh',)) == (OrientationId.DWH,)
    assert allowed_orientations(('whd', 'hwd')) == (OrientationId.WHD, OrientationId.HWD)
    for orientation in ('dhw', 'hdw'):
        with pytest.raises(ValueError, match='UNSUPPORTED_OPERATION_ORIENTATION'):
            allowed_orientations((orientation,))
    for invalid in ((), ('wdh', 'wdh'), ('invented',)):
        with pytest.raises(ValueError):
            allowed_orientations(invalid)


def test_context_binds_exact_frozen_map_and_actual_start_without_copying_map():
    identity, _ = fixture()
    snapshot = baseline()
    identity = replace(identity, model_sha256=snapshot.model_hash,
        geometry_hash=snapshot.geometry_hash, map_revision=snapshot.map_revision,
        scene_revision=snapshot.scene_revision,
        snapshot_id=hashlib.sha256(repr(snapshot.identity).encode()).hexdigest())
    context = SearchContext(identity, snapshot, joints(0.), 'tool', ('wdh',), 'policy', 20.)
    assert context.snapshot is snapshot
    with pytest.raises(FrozenInstanceError):
        context.deadline = 30.
    with pytest.raises(ValueError, match='SNAPSHOT_IDENTITY_MISMATCH'):
        replace(context, snapshot=replace(snapshot, scene_cdr=snapshot.scene_cdr+b'changed'))
    with pytest.raises(ValueError, match='SNAPSHOT_IDENTITY_MISMATCH'):
        replace(context, identity=replace(identity, map_revision=identity.map_revision+1))


def test_permutation_id_does_not_discard_directed_physical_rotation():
    pose = Transform((.2, .3, .8), (0., 0., 0., 1.))
    first = PlacementProposal('first', pose, 'wdh', 'support', {'ep'})
    second = replace(first, container_from_settled_box=Transform(pose.translation, (0., 0., 1., 0.)))
    assert first.orientation_id == second.orientation_id
    assert first.container_from_settled_box != second.container_from_settled_box
    assert first.container_from_settled_box.translation[2] == .8  # absolute, not a size


def witness():
    return LocalBranchWitness('PICK', (joints(0.), joints(.005)),
        (joints(.005), joints(.01)), OPERATION_JOINTS, (0,), ('original-rpc',))


def test_branch_identity_preserves_same_contact_different_path_and_raw_winding():
    original = witness()
    changed_entry = replace(original, incoming=(joints(.001), joints(.005)))
    winding = replace(original,
        incoming=tuple((*q[:5], q[5]+6.283185307179586) for q in original.incoming),
        outgoing=tuple((*q[:5], q[5]+6.283185307179586) for q in original.outgoing))
    assert len({original.path_identity, changed_entry.path_identity, winding.path_identity}) == 3
    assert replace(original, seed_indices=(2,), validation_sources=('other-rpc',)).path_identity == original.path_identity


def test_partial_search_can_carry_valid_witness_without_becoming_negative_cache():
    result = WorkResult('result', 'witness-key', 'attempt-key', ResultState.VALID,
        (witness(),), False, (), 'DEADLINE', .2, 'original-rpc', ('response.cdr',))
    assert result.payload and not result.search_complete
    with pytest.raises(ValueError, match='EXPLICIT_REJECTION_SCOPE_REQUIRED'):
        replace(result, state=ResultState.REJECTED)
