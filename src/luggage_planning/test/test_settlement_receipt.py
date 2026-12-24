"""Only the successfully dispatched place leg can supply release evidence."""
from dataclasses import asdict, replace
import json
from types import SimpleNamespace as NS

import pytest

from luggage_mapping.source import OperationMapSource
from luggage_packing.continuous_support import CONTINUOUS, support_settings
from luggage_planning.joint_operation import revalidation, runtime_ports
from luggage_planning.joint_operation.recovery_ports import HeldRecoveryPorts
from luggage_planning.placement_prior.contracts import Snapshot, Transform


IDENTITY = Transform((0., 0., 0.), (0., 0., 0., 1.))
TARGET = replace(IDENTITY, translation=(0., 0., 1.175))
INTERVAL = (.024, .029)
SUCCESS = NS(submitted=True, terminal=True, success=True)


@pytest.fixture
def ports(monkeypatch):
    p = object.__new__(runtime_ports.OperationRuntimePorts)
    p.plan = NS(identity='id', plan_digest='plan', candidate_id='candidate', certificate_id='cert',
                world_from_settled_box=TARGET)
    p.container, p.model, p.pickup_id = IDENTITY, object(), 'payload'
    p.geometry = NS(digest=lambda: 'actual', measured_dimensions_wdh=(.04, .04, .25))
    p.snapshot = Snapshot('scene', 3, 'hull', 'model', IDENTITY, b'surface', b'scene')
    source = OperationMapSource('scene', 'hull', '1', 3, 2, 11, 'a'*64, 'ros', 1, 'b'*64)
    p.last_map = NS(volume=NS(elevation_evidence_digest='elevation'), source=source, surface=None)
    p.map_port, p.refresh = NS(), None
    p.vertical_policy, p.vertical = object(), NS(release_gap_m=.015)
    p.margin = p.vertical_margin = 0.
    p.support_params = support_settings(CONTINUOUS)
    p.released = p.stopped = False
    p.deadline, p.cancelled = float('inf'), lambda: p.stopped
    p.prefetch_job = NS(finish=lambda **kw: None)
    p.joints, p.capture = lambda: NS(positions=()), lambda: p.last_map
    p.node = NS(get_clock=lambda: NS(now=lambda: NS(nanoseconds=9)))
    p.records, p.commands = [], []
    p.record = lambda name, data: p.records.append((name, json.loads(data)))
    p.vacuum_ok = p.native_ok = True
    p.release_vacuum = lambda deadline, op: p.commands.append(op) or NS(success=p.vacuum_ok)
    p.fk = replace(TARGET, translation=(.0001, 0., 1.175))
    monkeypatch.setattr(revalidation, 'settled_box_from_release', lambda *args: p.fk)
    p.verdict = dict(accepted=True, support_model=CONTINUOUS, elevation_evidence_digest='elevation',
                     predicted_settlement_interval_m=INTERVAL)

    def check(*args, on_verdict, **kwargs):
        on_verdict(p.verdict)
        return (p.verdict['accepted'],)

    def validate(plan, *, admit_settled_box, snapshot, geometry, next_leg_index, **kwargs):
        admitted = admit_settled_box(snapshot, geometry, TARGET, released_box_target=p.fk)
        receipt = NS(accepted=admitted and p.native_ok, reason='', next_leg_index=next_leg_index,
                     plan_digest=plan.plan_digest, attachment_geometry_digest=geometry.digest(),
                     identity=plan.identity, certificate_id=plan.certificate_id)
        return NS(receipt=receipt, native_validation_id='native', current_scene_sha256='scene')

    monkeypatch.setattr(runtime_ports, 'admit_placement_targets', check)
    p.native = NS(validate=validate)
    return p


@pytest.mark.parametrize('fault', ['refusal', 'native', 'source', 'retry', 'cancel', 'cleanup', 'other_leg'])
def test_failed_attempt_cannot_authorize_release(ports, fault):
    p = ports
    p.native_ok = fault != 'native'
    p.verdict['accepted'] = fault != 'refusal'
    p.validate(3 if fault == 'other_leg' else 4)
    p.stopped = fault == 'cancel'
    p.finish_place_motion(NS(submitted=False, terminal=True, success=False) if fault == 'source' else SUCCESS)
    if fault == 'retry':
        p.native_ok = False
        p.validate(4)
    if fault == 'cleanup':
        p.finish_action()
    assert p._pending_settlement is p._accepted_settlement is None
    with pytest.raises(ValueError, match='SETTLEMENT_RECEIPT_REQUIRED'):
        p.release()
    assert not p.commands


@pytest.mark.parametrize('field', ['elevation_evidence_digest', 'predicted_settlement_interval_m'])
def test_incomplete_verdict_never_staged(ports, field):
    del ports.verdict[field]
    with pytest.raises(ValueError, match='SETTLEMENT_ADMISSION_MISMATCH'):
        ports.validate(4)
    assert ports._pending_settlement is ports._accepted_settlement is None


@pytest.mark.parametrize('fault', ['plan', 'candidate', 'actual', 'requested', 'fk', 'gap', 'policy',
                                   'digest', 'snapshot', 'source', 'native', 'cancel'])
def test_stale_settlement_receipt_refuses_before_vacuum(ports, fault):
    p = ports
    p.validate(4)
    assert p._accepted_settlement is None
    p.finish_place_motion(SUCCESS)
    if fault == 'plan':
        p.plan.plan_digest = 'changed'
    elif fault == 'candidate':
        p.plan.candidate_id = 'changed'
    elif fault == 'actual':
        p.geometry.digest = lambda: 'changed'
    elif fault == 'requested':
        p.plan.world_from_settled_box = IDENTITY
    elif fault == 'fk':
        p.fk = TARGET
    elif fault == 'gap':
        p.vertical.release_gap_m = .01
    elif fault == 'policy':
        p.support_params['min_support_ratio'] = .8
    elif fault == 'digest':
        p.last_map.volume.elevation_evidence_digest = 'changed'
    elif fault == 'snapshot':
        p.snapshot = replace(p.snapshot, scene_cdr=b'changed')
    elif fault == 'source':
        p.last_map.source = replace(p.last_map.source, observed_revision=3)
    elif fault == 'native':
        p.validated.native_validation_id = 'changed'
    else:
        p.stopped = True
    with pytest.raises(ValueError, match='SETTLEMENT_RECEIPT_MISMATCH'):
        p.release()
    assert not p.commands and p._accepted_settlement is None


def test_failed_vacuum_consumes_attempt_and_recovery_is_independent(ports):
    p = ports
    p.validate(4)
    p.finish_place_motion(SUCCESS)
    p.vacuum_ok = False
    assert not p.release() and not p.released
    with pytest.raises(ValueError, match='SETTLEMENT_RECEIPT_REQUIRED'):
        p.release()
    recovery = object.__new__(HeldRecoveryPorts)
    recovery.base, recovery.skip = p, NS(deadline=p.deadline)
    p.vacuum_ok = True
    assert recovery.release_command().success
    assert p.commands == ['confirm_release', 'recovery_confirm_release']
    p.recovery_release = True
    assert p._released_prediction() == {}


def test_retreat_preserves_frozen_interval_and_final_exploration_record(ports):
    p = ports
    p.validate(4)
    p.finish_place_motion(SUCCESS)
    assert p.release()
    assert p.validate(5).receipt.accepted
    assert p.released_settlement_interval_m == INTERVAL

    def capture(revision, stamp):
        grid = dict(resolution_m=.02, origin_xy_container=(-.02, -.02),
                    state=[['occupied']*2]*2, confidence=[['sensor']*2]*2,
                    surface_z_container=[[1.30]*2]*2)
        stats = dict(valid=[True]*4, support_valid=[True]*4, mean_z_container=[1.274]*4,
                     var_z_m2=[0.]*4, last_stamp_ns=[stamp]*4)
        surface = NS(record=lambda: grid, confirmation=lambda: dict(elevation_stats_v1=stats))
        return NS(surface=surface, source=replace(p.last_map.source, map_revision=revision,
                                                 last_integrated_stamp_ns=revision+10))

    initial, final = capture(4, 9), capture(5, 15)
    p.capture = lambda **kw: initial
    assert p.adopt_observed_release(10, explore=lambda *args: final) is final
    start, end = [data for name, data in p.records if name == 'observed_release.json']
    assert not start['accepted'] and not start['final']
    assert end['accepted'] and end['final'] and end['source'] == asdict(final.source)
    assert end['matched_columns'] == end['sample_columns'] == 4
    assert end['predicted_settlement_interval_m'] == list(INTERVAL)
    assert end['midpoint_top_z_container'] == pytest.approx(1.2735)
