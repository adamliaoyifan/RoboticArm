"""Actual lease assembly separates map content from request/acquisition identity."""
import json

from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_mapping.source import same_planning_source_identity


def snapshot(*, request_id='first', observed=2, stamp=10, occupied=False, unknown=False,
             measured=None):
    hull = cuboid_from_inner_size((.2,.2,.2), floor_z=.53).descriptor()
    config = ObserverConfiguration(json.dumps(hull).encode(), .1, 'a'*64, (2,2,2))
    identity = dict(epoch=1,map_revision=3,observed_revision=observed,
        last_integrated_stamp_ns=stamp,geometry_hash=hull['geometry_hash'],
        config_digest='a'*64,clock_domain='ros',initialization_id='',declared_by='',initialization_stamp_ns=0)
    states = [1]*8
    states[0] = 2 if occupied else 0 if unknown else 1
    columns = [dict(x=x,y=y,active_count=2,known_count=1 if unknown and x==y==0 else 2,
        has_occupied=occupied and x==y==0,top_z=.63 if occupied and x==y==0 else 0.)
        for x in range(2) for y in range(2)]
    if measured is not None:
        for column in columns:
            value = measured[column['x']][column['y']]
            column['has_measured_top'] = value is not None
            column['measured_top_z'] = value
    return assemble_snapshot(config,identity,4,columns,states,scene_revision='scene',request_id=request_id)


def test_independent_requests_share_content_but_keep_their_own_correlation():
    first,second = snapshot(),snapshot(request_id='second')
    assert first.source == second.source
    assert first.surface.record()['request_id']=='first'
    assert second.surface.record()['request_id']=='second'
    assert first.surface.record_json != second.surface.record_json


def test_repeated_observation_keeps_content_without_renewing_original_age():
    first,later = snapshot(),snapshot(request_id='later',observed=20,stamp=100)
    assert same_planning_source_identity(first.source,later.source)
    assert first.source.last_integrated_stamp_ns==10
    assert later.source.last_integrated_stamp_ns==100
    assert first.surface.record()['stamp_ns']==10


def test_occupancy_and_known_space_changes_are_content_changes():
    first = snapshot()
    assert not same_planning_source_identity(first.source,snapshot(occupied=True).source)
    assert not same_planning_source_identity(first.source,snapshot(unknown=True).source)


def test_measured_channel_rides_confirmation_never_record():
    plain = snapshot()
    # Old captures without the arrays read as absent everywhere.
    assert 'measured_top_z_container' not in plain.surface.record()
    assert plain.surface.confirmation()['measured_top_z_container'] == [[None]*2 for _ in range(2)]
    measured = [[1.271,None],[None,2.5]]
    with_heights = snapshot(measured=measured)
    conf = with_heights.surface.confirmation()
    assert conf['measured_top_z_container'] == measured
    # Comparison-only: the record, content digest and identity never see it.
    assert 'measured_top_z_container' not in with_heights.surface.record()
    assert with_heights.surface.record_json == plain.surface.record_json
    assert with_heights.source == plain.source


def test_measured_flag_gates_the_payload_both_ways():
    hull = cuboid_from_inner_size((.2,.2,.2), floor_z=.53).descriptor()
    config = ObserverConfiguration(json.dumps(hull).encode(), .1, 'a'*64, (2,2,2))
    identity = dict(epoch=1,map_revision=3,observed_revision=2,
        last_integrated_stamp_ns=10,geometry_hash=hull['geometry_hash'],
        config_digest='a'*64,clock_domain='ros',initialization_id='',declared_by='',initialization_stamp_ns=0)
    columns = [dict(x=x,y=y,active_count=2,known_count=2,has_occupied=False,top_z=0.,
                    has_measured_top=False,measured_top_z=9.9)
               for x in range(2) for y in range(2)]
    columns[0]['has_measured_top'] = True
    columns[0]['measured_top_z'] = 0.0
    captured = assemble_snapshot(config,identity,4,columns,[1]*8,
        scene_revision='scene',request_id='first')
    conf = captured.surface.confirmation()['measured_top_z_container']
    # A present height reports even a 0.0; a false flag keeps the payload out.
    assert conf[0][0] == 0.0
    assert conf[1][1] is None
