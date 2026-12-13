"""Completion is not inferred from a cancelled, closed or failed producer."""
import pytest
from luggage_planning.joint_operation.proposal_group_reuse import CompletedProposalGroups


def test_complete_group_is_skipped_but_changed_inputs_and_evicted_group_run():
    owner=CompletedProposalGroups(capacity=2);calls=[]
    def factory(stop):calls.append(1);yield 'a';yield 'b'
    assert list(owner.rows(('geometry','contact',1),factory,lambda:False))==['a','b']
    assert list(owner.rows(('geometry','contact',1),factory,lambda:False))==[]
    assert list(owner.rows(('geometry','other-contact',1),factory,lambda:False))==['a','b']
    assert list(owner.rows(('other-geometry','contact',1),factory,lambda:False))==['a','b']
    assert list(owner.rows(('geometry','contact',1),factory,lambda:False))==['a','b']
    assert len(calls)==4 and len(owner.completed)==2
    assert owner.hits==1 and owner.evictions==2


@pytest.mark.parametrize('interruption', ['before_first','after_first','closed','error'])
def test_incomplete_group_cannot_poison_following_visit(interruption):
    owner=CompletedProposalGroups();closed=[]
    def factory(stop):
        try:
            if interruption=='before_first' and stop():return
            yield 'a'
            if interruption=='error':raise ValueError('controlled')
            if interruption=='after_first' and stop():return
            yield 'b'
        finally:closed.append(True)
    rows=owner.rows('key',factory,lambda:True)
    if interruption=='error':
        with pytest.raises(ValueError,match='controlled'):list(rows)
    elif interruption=='closed':
        assert next(rows)=='a';rows.close()
    else:list(rows)
    assert not owner.completed and closed
    assert list(owner.rows('key',lambda stop:iter(('a','b')),lambda:False))==['a','b']


def test_completed_empty_group_is_valid_but_concurrent_unfinished_visit_is_not_skipped():
    owner=CompletedProposalGroups();pending=owner.rows('key',lambda stop:iter(('a','b')),lambda:False)
    assert next(pending)=='a'
    assert list(owner.rows('key',lambda stop:iter(('a','b')),lambda:False))==['a','b']
    pending.close()
    assert list(owner.rows('empty',lambda stop:iter(()),lambda:False))==[]
    assert 'empty' in owner.completed


@pytest.mark.parametrize('nominal,rebind',[(False,False),(True,False),(True,True)])
def test_real_compact_group_key_covers_all_consumed_seed_fields(nominal,rebind):
    from test_placement_frontier import fixture,geometry,slot
    from luggage_planning.joint_operation.placement_frontier import compact_placements
    from luggage_planning.joint_operation.priority_placement import PriorityRanking
    surface,admission=fixture();box=geometry(offset=.04,tilt=.08)
    ranking=PriorityRanking(box.measured_dimensions_wdh,surface)
    seeds=[slot('one',(.22,-.1,.59)),slot('two',(.23,.1,.59))]
    assert ranking.region_key(seeds[0])==ranking.region_key(seeds[1])
    expected=[tuple(compact_placements(p,box,admission,ranking,stop_requested=lambda:False,
        nominal_anchors=nominal,rebind_support=rebind)) for p in seeds]
    assert expected[0]==expected[1]
    owner=CompletedProposalGroups();observed=[]
    for p in seeds:
        pose=p.container_from_box
        key=(box.digest(),'same-validated-contact',pose.translation[2],pose.quaternion_xyzw,ranking.region_key(p))
        observed.append(tuple(owner.rows(key,lambda stop:compact_placements(p,box,admission,ranking,
            stop_requested=stop,nominal_anchors=nominal,rebind_support=rebind),lambda:False)))
    assert observed==[expected[0],()]
    assert owner.hits==1
