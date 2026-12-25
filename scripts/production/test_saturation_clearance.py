from copy import deepcopy

import pytest

from chain_controller import CommandTimeline, ControllerReplay
from test_saturation_controller import journal, refresh, save
from test_saturation_suffix import synthetic_scenes


@pytest.mark.parametrize('offset_ns', [-4, -1, 0, 1])
def test_selected_clearance_must_be_live_at_dispatch(tmp_path, synthetic_scenes, offset_ns):
    folder, plan, groups = journal(tmp_path)
    sent = dict(groups[-1])['motion_acceptance']['send_return_monotonic_ns']
    rows = save(folder, groups)
    synthetic_scenes.view.return_value = (sent + offset_ns) / 10**9
    if offset_ns > 0:
        audit = ControllerReplay({})
        audit.verify(folder, plan, rows)
        assert audit.dispatches[-1][0] == dict(groups[-1])['motion_acceptance']['send_begin_monotonic_ns']
    else:
        with pytest.raises(ValueError, match='CONTROLLER_VIEW_ULD'):
            ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('trial', ['earlier', 'later', 'unanswered'])
@pytest.mark.parametrize('selected_live', [False, True])
def test_optimizer_trial_cannot_replace_selected_clearance(tmp_path, synthetic_scenes, trial, selected_live):
    folder, plan, groups = journal(tmp_path)
    events = groups[-1]
    candidate = deepcopy(events[1:3])
    for _, message in candidate:
        message.route_digest = '3'*64
    if trial == 'unanswered':
        candidate.pop()
    insert = 1 if trial == 'earlier' else 3
    events[insert:insert] = candidate
    sent = dict(events)['motion_acceptance']['send_return_monotonic_ns']
    live, stale = (sent+1)/10**9, (sent-1)/10**9
    expires = [live, stale] if selected_live else [stale, live]
    synthetic_scenes.view.side_effect = expires[::-1] if trial == 'earlier' else expires
    rows = save(folder, groups)
    if selected_live:
        ControllerReplay({}).verify(folder, plan, rows)
    else:
        with pytest.raises(ValueError, match='CONTROLLER_VIEW_ULD'):
            ControllerReplay({}).verify(folder, plan, rows)
    assert synthetic_scenes.view.call_count == 2


@pytest.mark.parametrize('refreshed', [False, True])
def test_source_retry_uses_only_the_new_attempt_clearance(tmp_path, synthetic_scenes, refreshed):
    folder, plan, groups = journal(tmp_path)
    events = groups[-1]
    retry = dict(attempt=0, success=False, terminal=True, submitted=False, reason='CURRENT_SOURCE_CHANGED')
    events[-1][1]['attempt'] = 1
    events[1:1] = [*events[1:5], ('explore_motion_outcome.json', retry), *refresh()]
    sent = dict(events)['motion_acceptance']['send_return_monotonic_ns']
    live, stale = (sent+1)/10**9, (sent-1)/10**9
    synthetic_scenes.view.side_effect = [stale, live] if refreshed else [live, stale]
    rows = save(folder, groups)
    if refreshed:
        ControllerReplay({}).verify(folder, plan, rows)
    else:
        with pytest.raises(ValueError, match='CONTROLLER_VIEW_ULD_EXPIRED'):
            ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('selected', [False, True])
def test_only_selected_clearance_must_be_unambiguous(tmp_path, synthetic_scenes, selected):
    folder, plan, groups = journal(tmp_path)
    events = groups[-1]
    trial = deepcopy(events[1:3])
    if not selected:
        for _, message in trial:
            message.route_digest = '7'*64
    events[3:3] = trial if selected else trial*2
    sent = dict(events)['motion_acceptance']['send_return_monotonic_ns']
    live, stale = (sent+1)/10**9, (sent-1)/10**9
    synthetic_scenes.view.side_effect = [stale, live] if selected else [live, stale, stale]
    rows = save(folder, groups)
    if selected:
        with pytest.raises(ValueError, match='CONTROLLER_VIEW_AMBIGUOUS'):
            ControllerReplay({}).verify(folder, plan, rows)
    else:
        ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('fault', ['no_begin', 'no_return', 'no_write', 'before_write', 'at_write', 'reversed',
                                   'late', 'null', 'bool', 'float', 'instant', 'at_acceptance'])
def test_guarded_send_brackets_transport_after_dispatch_write(tmp_path, synthetic_scenes, fault):
    folder, plan, groups = journal(tmp_path)
    ack = dict(groups[-1])['motion_acceptance']
    intent = dict(groups[-1])['motion_dispatch.json']['monotonic_ns']
    if fault == 'no_begin':
        del ack['send_begin_monotonic_ns']
    elif fault == 'no_return':
        del ack['send_return_monotonic_ns']
    elif fault in ('before_write', 'at_write'):
        ack['send_begin_monotonic_ns'] = intent + int(fault == 'at_write')
    elif fault == 'reversed':
        ack['send_return_monotonic_ns'] = ack['send_begin_monotonic_ns'] - 1
    elif fault == 'late':
        ack['send_return_monotonic_ns'] = intent + 11
    elif fault == 'null':
        ack['send_begin_monotonic_ns'] = ack['send_return_monotonic_ns'] = None
    elif fault == 'bool':
        ack['send_begin_monotonic_ns'] = True
    elif fault == 'float':
        ack['send_return_monotonic_ns'] = float(intent + 3)
    elif fault == 'instant':
        ack['send_return_monotonic_ns'] = ack['send_begin_monotonic_ns']
    elif fault == 'at_acceptance':
        ack['send_return_monotonic_ns'] = intent + 10
    rows = save(folder, groups)
    if fault == 'no_write':
        del rows[-5]['written_monotonic_ns']
    if fault in ('instant', 'at_acceptance'):
        ControllerReplay({}).verify(folder, plan, rows)
    else:
        with pytest.raises(ValueError, match='CONTROLLER_VIEW_SEND_ORDER'):
            ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('offset_ns', [-9, -1, 0, 1])
def test_historical_view_requires_clearance_through_acceptance(tmp_path, synthetic_scenes, offset_ns):
    folder, plan, groups = journal(tmp_path)
    ack = dict(groups[-1])['motion_acceptance']
    del ack['send_begin_monotonic_ns'], ack['send_return_monotonic_ns']
    rows = save(folder, groups)
    synthetic_scenes.view.return_value = (rows[-4]['monotonic_ns'] + offset_ns) / 10**9
    if offset_ns > 0:
        audit = ControllerReplay({})
        audit.verify(folder, plan, rows)
        assert audit.dispatches[-1][0] == rows[-5]['written_monotonic_ns']
    else:
        with pytest.raises(ValueError, match='CONTROLLER_VIEW_ULD_EXPIRED'):
            ControllerReplay({}).verify(folder, plan, rows)


def test_guarded_command_window_opens_at_send_begin(tmp_path, synthetic_scenes):
    folder, plan, groups = journal(tmp_path)
    rows = save(folder, groups)
    begin = dict(groups[-1])['motion_acceptance']['send_begin_monotonic_ns']
    for i, row in enumerate(rows[-3:]):
        row['monotonic_ns'] = begin + 10**9 + i
    audit = ControllerReplay({})
    audit.verify(folder, plan, rows)
    initial = [.6]*6
    clock = CommandTimeline(audit.dispatches[-1:], initial)
    with pytest.raises(ValueError, match='CONTROLLER_UNDISPATCHED'):
        clock.step(dict(seq=1, q=initial, received_ns=begin-1, target=[.61]*6))
    clock = CommandTimeline(audit.dispatches[-1:], initial)
    clock.step(dict(seq=1, q=initial, received_ns=begin-1, target=initial))
    for i in range(100):
        t = i/100
        position = .6 + .05*t + .05*(10*t**3 - 15*t**4 + 6*t**5)
        clock.step(dict(seq=i+2, received_ns=begin+i*10**7, target=[position]*6))
    clock.step(dict(seq=102, received_ns=begin+10**9, target=[.7]*6))
    clock.finish()
