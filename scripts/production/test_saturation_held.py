import numpy as np
import pytest

from chain_records import iter_rows
from chain_vacuum import check_vacuum, read
from luggage_newton.vacuum import FRAME
from test_saturation_vacuum import capture, lines, second_journal, write


def replay(capture, rows):
    world = capture[0]
    for row in rows:
        row['bodies'] = [[0.]*6 + [1.] + [0.]*6] * (row['arrival']['generation']//2)
        row['bodies'].append(row['pose'] + row['twist'])
        if row['phase'] == 'HELD':
            row.update(contacts=0, payload_clearance=dict(gap_m=.01), placed_clearance=dict(gap_m=.02))
    lines(world/'steps.jsonl', rows)
    held = check_vacuum(*capture)
    for row in iter_rows(world/'steps.jsonl'):
        held.step(row)


def test_rotating_tool_then_free_integration_on_two_loads(capture):
    rows = list(iter_rows(capture[0]/'steps.jsonl'))
    for first in (2, 8):
        tcp = np.eye(4)
        tcp[:3, 3] = [.25, 0., .875]
        rows[first].update(base_fk={FRAME: tcp.tolist()}, tcp_velocity=[.5, 0., 0., 0., 2., 0.],
                           pose=[.25, 0., 1., -1., 0., 0., 0.], twist=[.75, 0., 0., 0., 2., 0.])
        free = rows[first + 2]
        free['pose'][2] -= .0005145
        free['twist'][2] = -.098
    replay(capture, rows)


@pytest.mark.parametrize('fault', ['floor', 'lateral', 'rotation', 'linear', 'angular', 'tcp', 'velocity'])
def test_corrupt_held_sample_with_matching_body_and_positive_clearance(capture, fault):
    rows = list(iter_rows(capture[0]/'steps.jsonl'))
    row = rows[8]
    if fault == 'floor':
        row['pose'][2] = -1.
    elif fault == 'lateral':
        row['pose'][0] = .125
    elif fault == 'rotation':
        row['pose'][3:] = [0., 0., 1., 0.]
    elif fault == 'linear':
        row['twist'][1] = .25
    elif fault == 'angular':
        row['twist'][4] = .25
    elif fault == 'tcp':
        row['base_fk'][FRAME][0][3] = .125
    else:
        row['tcp_velocity'][3] = 2.
    with pytest.raises(ValueError, match='VACUUM_HELD_SAMPLE:9'):
        replay(capture, rows)


def test_release_and_raw_switch_agree_but_payload_has_slipped(capture):
    world = capture[0]
    rows = list(iter_rows(world/'steps.jsonl'))
    events = list(iter_rows(world/'vacuum.jsonl'))
    release = events[-1]
    row = rows[release['seq']-1]
    row['pose'][0] += .125
    for side in ('prior', 'before', 'after'):
        release['switch'][side]['pose'] = row['pose']
    lines(world/'vacuum.jsonl', events)
    with pytest.raises(ValueError, match='VACUUM_HELD_SAMPLE:10'):
        replay(capture, rows)


def test_carry_fault_still_checks_every_sample_after_last_attach(capture):
    world, arrivals, truth, _ = capture
    driver = world/'operation/driver/manifest.json'
    facts = read(driver)
    facts['cycles'].pop()
    facts['completed_boxes'].pop()
    write(driver, facts)
    journal, records = second_journal(world)
    for record in records[-2:]:
        (journal/record['file']).rename(world/record['file'])
    write(journal/'manifest.json', dict(records=records[:-4]))
    lines(world/'vacuum.jsonl', list(iter_rows(world/'vacuum.jsonl'))[:-1])
    rows = list(iter_rows(world/'steps.jsonl'))
    for row in rows[10:]:
        row.update(phase='HELD', mask='held')
    fault = world, arrivals[:-1], truth[:-1], 1
    replay(fault, rows)
    rows[10]['twist'][2] = -.098
    with pytest.raises(ValueError, match='VACUUM_HELD_SAMPLE:11'):
        replay(fault, rows)
    rows[10].update(phase='RELEASED', mask='empty')
    with pytest.raises(ValueError, match='VACUUM_HELD_OWNER:11'):
        replay(fault, rows)
