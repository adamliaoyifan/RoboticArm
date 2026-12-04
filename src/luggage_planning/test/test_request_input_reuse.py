"""Request ownership, semantic equality, invalidation and early-check parity."""
from dataclasses import replace
from types import SimpleNamespace

import pytest
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message, serialize_message
from luggage_msgs.srv import CheckGraspLocalPaths

from luggage_planning.joint_operation.search_keys import RequestInputKeys, connection_key
from luggage_planning.joint_operation.shared_search_ports import SharedPhasePort
from luggage_planning.joint_operation.bound_target_prefilter import BoundTargetPrefilter
from luggage_planning.joint_operation.endpoints import build_local_query
from luggage_planning.joint_operation.target_geometry_prefilter import prefilter_place_targets
from luggage_planning.joint_operation.candidate_geometry import materialize_candidate, BoundCandidateGeometry
from test_search_session import session_fixture
from test_joint_search import Phases
from test_joint_operation_target_geometry_prefilter import box
from luggage_planning.placement_prior.contracts import Transform


def test_scene_key_decodes_once_and_never_accepts_supplied_hash_for_changed_fields():
    session, candidate, _ = session_fixture()
    keys = RequestInputKeys()
    snapshot = candidate.scenes.pick
    first = keys.scene(snapshot)
    for _ in range(10): assert keys.scene(snapshot) == first
    assert keys.scene_decodes == 1 and keys.scene_hits == 10
    scene = deserialize_message(snapshot.scene_cdr, PlanningScene)
    scene.world.collision_objects.append(box('new-obstacle'))
    changed = replace(snapshot, scene_cdr=serialize_message(scene))
    assert changed.scene_content_hash == snapshot.scene_content_hash
    assert keys.scene(changed) != first
    rebuilt = replace(snapshot, scene_cdr=serialize_message(
        deserialize_message(snapshot.scene_cdr, PlanningScene)))
    assert keys.scene(rebuilt) == first
    assert keys.scene_decodes == 3
    assert connection_key(session.context_key, snapshot, (0,)*6, (1,)*6,
        scene_key=first) != connection_key(session.context_key, changed, (0,)*6, (1,)*6,
        scene_key=keys.scene(changed))


def test_phase_keys_build_once_and_prepared_identity_is_checked(monkeypatch):
    import luggage_planning.joint_operation.shared_search_ports as module
    session, candidate, clock = session_fixture()
    native = Phases(clock)
    port = SharedPhasePort(session, native)
    real = module.build_phase_query
    calls=[]
    def build(*args, **kwargs):
        calls.append(args)
        return real(*args, **kwargs)
    monkeypatch.setattr(module, 'build_phase_query', build)
    keys = port.work_keys(candidate, 'PICK', budget_s=2.)
    result = port.solve_phase(candidate, 'PICK', request_id='one', deadline=20.,
        cancelled=lambda:False, attempt_budget_s=2., prepared_keys=(session.context_key,*keys))
    again = port.solve_phase(candidate, 'PICK', request_id='two', deadline=20.,
        cancelled=lambda:False, attempt_budget_s=2., prepared_keys=(session.context_key,*keys))
    assert result is again and len(native.calls) == len(calls) == 1
    with pytest.raises(ValueError, match='CONTEXT_MISMATCH'):
        port.solve_phase(candidate, 'PICK', request_id='three', deadline=20.,
            cancelled=lambda:False, prepared_keys=('stale-context',*keys))


@pytest.mark.parametrize('x', [0., .1, 1., 5.])
def test_bound_check_matches_materialized_scene_checker(x):
    from dataclasses import fields
    session, candidate, _ = session_fixture()
    snapshot = session.context.snapshot
    scene = deserialize_message(snapshot.scene_cdr, PlanningScene)
    p = candidate.world_from_release_box.translation
    scene.world.collision_objects.append(box('probe',center=(p[0]+x,p[1],p[2]), dimensions=(.3,.3,.3)))
    snapshot = replace(snapshot, scene_cdr=serialize_message(scene))
    bound = BoundCandidateGeometry(**{f.name:getattr(candidate,f.name) for f in fields(BoundCandidateGeometry)})
    materialized = materialize_candidate(snapshot,bound,pickup_object_id=candidate.scenes.pickup_object_id)
    old = prefilter_place_targets(build_local_query(materialized,service=CheckGraspLocalPaths,
        request_id='parity',budget_s=1.))
    captured=[]
    early = BoundTargetPrefilter(snapshot,candidate.scenes.pickup_object_id,
        recorder=lambda kind,value:captured.append((kind,value)))
    assert early(bound) == old
    assert early(bound) == old
    assert [kind for kind,_ in captured].count('bound_prefilter_scene') == 1


def test_content_memoization_preserves_complete_legacy_keys():
    session, candidate, _ = session_fixture()
    old, new = RequestInputKeys(), RequestInputKeys(content_reuse=True)
    snapshot = candidate.scenes.pick
    for changes in ({}, {}, {'map_revision': snapshot.map_revision+1},
                    {'scene_revision': 'different'}, {'surface_cdr': b'different'}):
        value = replace(snapshot, **changes)
        assert old.scene(value) == new.scene(value)
    assert new.scene_decodes == 1
    assert new.scene_timing['content_hits'] == 4
    scene = deserialize_message(snapshot.scene_cdr, PlanningScene)
    scene.world.collision_objects.append(box('new-obstacle'))
    changed = replace(snapshot, scene_cdr=serialize_message(scene))
    assert new.scene(changed) == old.scene(changed)
    assert new.scene(changed) != new.scene(snapshot)
    assert new.scene_decodes == 2
