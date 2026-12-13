"""Finite group proofs must preserve every potentially competitive member."""
import math
from dataclasses import replace

from luggage_msgs.srv import PrepareJointOperationV2
from luggage_planning.joint_operation.layout_bounds import FiniteLayoutBound, strictly_dominated_prefix
from luggage_planning.joint_operation.preparation_search_policy import BatchedPreparationSearch
from test_placement_frontier import slot
from test_position_batches import source
from test_search_session import context_fixture


def test_group_proof_matches_all_members_for_each_live_incumbent():
    rows = tuple(slot(str(i), (x, 0., .59)) for i, x in enumerate((9., 12., 10., 12.)))
    prefix = lambda p: (False, p.container_from_box.translation[0])
    proof = FiniteLayoutBound.from_placements(rows, prefix, namespace='retained-group')
    _, _, clock = context_fixture()
    batches = source([], clock)
    policy = BatchedPreparationSearch()
    for incumbent in (None, (False, 8, True), (False, 9, False), (False, 10, False), None):
        batches.incumbent_score = lambda: incumbent
        rejected = policy.rejects_layout_group(batches, proof.prefix, proof.group_id,
            group_size=proof.count, required_prefixes=(), stage='retained_group_pre_binding')
        assert rejected == all(strictly_dominated_prefix(prefix(p), incumbent) for p in rows)
    event = batches.trace[-1][1]
    assert event['stage'] == 'retained_group_pre_binding'
    assert event['group_size'] == len(rows)
    assert event['scope'] == 'strict_layout_dominance_not_infeasibility'


def test_missing_or_nonfinite_member_disables_whole_group_proof():
    rows = (slot('a', (0., 0., .59)), slot('b', (1., 0., .59)))
    assert FiniteLayoutBound.from_placements((), lambda p: (1,), namespace='g') is None
    for value in ((), (False, math.nan), (False, math.inf), ('unknown',)):
        assert FiniteLayoutBound.from_placements(rows,
            lambda p: (False, 12) if p.slot_id == 'a' else value, namespace='g') is None


def test_group_bound_uses_exact_member_values_without_coordinate_rounding():
    values = (math.nextafter(10., -math.inf), 10., math.nextafter(10., math.inf))
    rows = tuple(slot(str(i), (x, 0., .59)) for i, x in enumerate(values))
    proof = FiniteLayoutBound.from_placements(rows,
        lambda p: (False, p.container_from_box.translation[0]), namespace='g')
    assert proof.prefix == (False, values[0])
    assert not strictly_dominated_prefix(proof.prefix, (False, 10., False))


def test_preparation_wires_retained_group_to_live_policy():
    from test_search_coverage import coverage_case
    request, _, inputs, owner, local = coverage_case(native_cap=6)
    owner.search_policy.configuration = replace(owner.search_policy.configuration,
        mode='batched', placement_policy='priority')
    original = owner.search_policy.rejects_layout_group
    calls = []
    def reject(*args, **kwargs):
        calls.append(kwargs)
        return original(*args, **kwargs)
    owner.search_policy.rejects_layout_group = reject
    # Do not consume all native credits on the three initial seed positions
    # before their retained proposal generators have been visited.
    owner.search_policy.rejects_layout_prefix = lambda *args, **kwargs: True
    result = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
        deadline=40., revalidate=lambda *args: True,
        cancelled=lambda: any(c.get('stage') == 'retained_group_pre_binding' for c in calls))
    assert not result.success
    assert not local
    retained = [c for c in calls if c.get('stage') == 'retained_group_pre_binding']
    assert retained and all(c['group_size'] > 0 and c['required_prefixes'] == () for c in retained)
