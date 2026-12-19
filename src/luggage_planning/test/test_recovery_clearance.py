"""Pickup clearance is a positive area proof under continuous feeder hold."""
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from luggage_planning.joint_operation.recovery_clearance import ClearanceGuard, UNAVAILABLE
from test_held_recovery_v2 import case


@pytest.mark.parametrize('damage', ['no_sensor', 'empty_yolo', 'disabled_platform', 'no_hold',
    'occupied', 'unknown', 'stale', 'future', 'partial', 'region', 'arrival', 'provider',
    'authorization', 'digest', 'sample_interlock'])
def test_unqualified_pickup_area_refuses_before_plan(case, damage):
    c = case
    if damage == 'no_sensor':
        c.p.held_recovery.clearance_port = None
    if damage == 'empty_yolo':
        c.area.independent_area_sensor = False
    if damage == 'disabled_platform':
        c.base.static_world.box_vertices.clear()
    if damage == 'no_hold':
        c.area.held = False
    if damage == 'authorization':
        c.goal.pickup_clear_authorization_id = ''
    changes = dict(occupied=dict(status='OCCUPIED'), unknown=dict(status='UNKNOWN'),
        stale=dict(acquisition_stamp_ns=c.now[0]-250_000_001),
        future=dict(acquisition_stamp_ns=c.now[0]+1), partial=dict(coverage=.99),
        region=dict(region_id='uld'), arrival=dict(arrival_id='another'),
        provider=dict(provider_id='different'), digest=dict(evidence_digest=''),
        sample_interlock=dict(feeder_hold_interlocked=False))
    sample = c.area.read('hold-1', 'arrival')
    c.area.read = lambda *args: replace(sample, **changes.get(damage, {}))
    result = c.run()
    assert result.reason == UNAVAILABLE and result.retained_responsibility
    assert 'plan' not in c.effects and 'return_lower' not in c.effects
    assert c.p.owner.begin('next') is None and c.p.machine.may_have_payload


@pytest.mark.parametrize('stage', ['plan', 'return_lower'])
@pytest.mark.parametrize('damage', ['obstacle', 'interlock', 'stale'])
def test_changes_between_gates_prevent_next_command(case, stage, damage):
    def after(current):
        if current == stage:
            if damage == 'obstacle':
                case.area.status = 'OCCUPIED'
            if damage == 'interlock':
                case.area.held = False
            if damage == 'stale':
                case.area.age = 250_000_001
    case.after = after
    result = case.run()
    assert result.reason == UNAVAILABLE and result.retained_responsibility
    assert ('return_lower' in case.effects) == (stage == 'return_lower')
    assert 'release' not in case.effects and 'feeder_remove' not in case.effects


def test_interlock_drop_latches_even_if_clear_again(case):
    guard = ClearanceGuard(case.area, case.goal, NS(box_vertices={'pickup_platform': ()}),
                           lambda: case.now[0])
    case.area.age = 250_000_000
    assert guard.require_clear().status == 'CLEAR'
    case.area.held = False
    assert not guard.interlocked()
    case.area.held = True
    with pytest.raises(ValueError, match=UNAVAILABLE):
        guard.require_clear()


def test_actual_site_disables_platform_even_if_scanner_reports_clear(case):
    from pathlib import Path
    from luggage_description.scene_tf_config_utils import load_scene_tf_config
    from luggage_planning.motion.static_workspace import static_workspace_boxes
    path = Path(__file__).parents[2]/'luggage_description/config/scene_tf_site_20261210.yaml'
    config = load_scene_tf_config(str(path))
    case.base.static_world.box_vertices = {
        box.object_id: box for box in static_workspace_boxes(config)}
    assert 'pickup_platform' not in case.base.static_world.box_vertices
    assert case.run().reason == UNAVAILABLE
    assert not case.effects
