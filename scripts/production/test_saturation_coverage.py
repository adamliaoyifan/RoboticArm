from copy import deepcopy
from dataclasses import asdict, replace
import gzip
import json
from types import SimpleNamespace

import pytest

from luggage_mapping.source import OperationMapSource
import verify_live_decision as judge


def source(stamp):
    return OperationMapSource('scene', 'geometry', '1', 7, stamp, stamp, 'a'*64, 'ros', 1, 'b'*64)


def coverage(matched):
    return dict(expected_columns=560, matched_columns=matched, min_observed_ratio=.6,
                observed_ratio=matched/560, accepted=matched >= 336)


def observed(stamp, matched, final):
    row = coverage(matched)
    row.update(sample_columns=row.pop('expected_columns'), final=final, source=asdict(source(stamp)),
               release_stamp_ns=5, settled_view_stamp_ns=10, actual_acquisition_stamp_ns=stamp)
    row['accepted'] &= stamp >= 10
    return row


def history(views=1, *, initial=10, enabled=True):
    rows = [('settle_sample', dict(stamp_ns=10, stable=True))]
    count = 49 if views else 446
    stamp = 10
    if enabled:
        rows.append(('observed_release', observed(initial, count, False)))
        for i in range(views+1):
            settled = 10*(i+1)
            stamp = settled+i
            captures = [dict(source=asdict(source(stamp)), lease_attempts=1, receipt=None)]
            if i == 0 and initial < settled:
                captures.insert(0, dict(source=asdict(source(initial)), lease_attempts=1, receipt=None))
            if i:
                rows.extend([('explore_motion_outcome', dict(success=True, terminal=True, submitted=True)),
                             ('settle_sample', dict(stamp_ns=settled, stable=True))])
            rows.append(('explore_acquisitions', dict(release_stamp_ns=5, settled_stamp_ns=settled,
                                                       captures=captures)))
            top = coverage(49 if i < views else 446)
            if i:
                rows.append(('explore_view_observation', dict(capture_index=0, source=asdict(source(stamp)),
                                                              coverage=deepcopy(top))))
            rows.append(('explore_coverage', top))
        rows.append(('explore_side_completion', dict(executed_views=views, top_accepted=True,
            completion_policy='top_fresh', exit_reason='TOP_ACCEPTED_FRESH', coverage=deepcopy(top),
            source=asdict(source(stamp)), last_integrated_stamp_ns=stamp, settled_stamp_ns=settled,
            release_stamp_ns=5)))
    rows.append(('observed_release', observed(stamp, 446, True)))
    rows.append(('released_geometry_evidence', dict(baseline_source=asdict(source(initial)),
        observed_source=asdict(source(stamp)), settled_stamp_ns=10)))
    return rows


def check(rows, limit=3):
    profile = dict(operation_post_place_views=str(limit), post_place_min_coverage_ratio='0.6',
                   operation_post_place_completion_policy='top_fresh')
    final = OperationMapSource(**rows[-1][1]['observed_source'])
    return judge._saturation_coverage(rows, profile, final)['observed_ratio']


def test_failed_final_coverage_and_release_cannot_inherit_side_success():
    rows = history()
    assert check(rows) == 446/560
    last = dict(rows)
    last['explore_coverage'].update(coverage(49))
    last['observed_release'].update(observed(21, 49, True))
    with pytest.raises(ValueError):
        check(rows)


@pytest.mark.parametrize('views,initial', [(0, 10), (0, 6), (1, 8), (3, 10)])
def test_first_fresh_capture_through_last_allowed_view(views, initial):
    assert check(history(views, initial=initial)) == 446/560


def test_last_allowed_read_after_repeated_ranking():
    rows = history()
    rows.insert(4, deepcopy(rows[3]))
    final = dict(rows)
    captures = final['explore_acquisitions']['captures']
    captures.insert(0, dict(source=asdict(source(18)), lease_attempts=2, receipt=None))
    final['explore_view_observation']['capture_index'] = 2
    assert check(rows, limit=1) == 446/560
    captures[0]['source'] = asdict(source(20))
    with pytest.raises(ValueError):
        check(rows, limit=1)


def test_wakeup_may_precede_capture_on_the_same_map_revision():
    from luggage_mapping.receipt_window import IDENTITY_FIELDS

    rows = history()
    capture, = dict(rows)['explore_acquisitions']['captures']
    capture['receipt'] = dict(sensor_id='livox', observation_id='20', input_stamp_ns=20,
                              observed_revision=20, map_revision=7, last_integrated_stamp_ns=20,
                              identity={key: getattr(source(20), key) for key in IDENTITY_FIELDS})
    assert check(rows) == 446/560
    capture['receipt']['identity']['epoch'] = '2'
    with pytest.raises(ValueError):
        check(rows)


def test_success_on_last_read_without_motion():
    rows = history(0, initial=6)
    initial = next(row for name, row in rows if name == 'observed_release')
    initial.update(observed(6, 49, False))
    captures = dict(rows)['explore_acquisitions']['captures']
    captures.insert(1, dict(source=asdict(source(9)), lease_attempts=1, receipt=None))
    assert check(rows) == 446/560
    captures[0]['lease_attempts'] = 2
    with pytest.raises(ValueError):
        check(rows)


def test_no_motion_does_not_allow_contradictions_for_one_capture():
    rows = history(0)
    rows[1][1].update(observed(10, 49, False))
    with pytest.raises(ValueError):
        check(rows)
    rows = history(0, enabled=False)
    rows.insert(1, ('observed_release', observed(10, 49, False)))
    with pytest.raises(ValueError):
        check(rows, 0)


def test_view_cannot_reuse_success_or_exceed_allowance():
    rows = history()
    rows[1][1].update(observed(10, 446, False))
    rows[3][1].update(coverage(446))
    with pytest.raises(ValueError):
        check(rows)
    with pytest.raises(ValueError):
        check(history(2), 1)


def test_no_explorer_can_retry_a_failed_capture_but_requires_final_success():
    rows = history(0, initial=8, enabled=False)
    assert check(rows, 0) == 446/560
    rows.insert(1, ('observed_release', observed(10, 49, False)))
    rows[-2][1].update(observed(12, 446, True))
    rows[-1][1]['observed_source'] = asdict(source(12))
    assert check(rows, 0) == 446/560
    rows[-2][1].update(observed(12, 49, True))
    with pytest.raises(ValueError):
        check(rows, 0)


@pytest.mark.parametrize('name,change', [
    ('observed_release', dict(accepted=False)),
    ('observed_release', dict(final=False)),
    ('observed_release', dict(actual_acquisition_stamp_ns=20)),
    ('observed_release', dict(settled_view_stamp_ns=20)),
    ('observed_release', dict(source=asdict(source(20)))),
    ('observed_release', dict(matched_columns=445, observed_ratio=445/560)),
    ('observed_release', dict(sample_columns=560.)),
    ('observed_release', dict(observed_ratio=float('nan'))),
    ('observed_release', dict(matched_columns=561, observed_ratio=561/560)),
    ('observed_release', dict(sample_columns=0)),
    ('observed_release', dict(actual_acquisition_stamp_ns=21.)),
    ('observed_release', dict(min_observed_ratio=.7)),
    ('observed_release', dict(release_stamp_ns=6)),
    ('explore_coverage', coverage(49)),
    ('explore_view_observation', dict(coverage=coverage(445))),
    ('explore_view_observation', dict(source=asdict(source(20)))),
    ('explore_view_observation', dict(capture_index=1)),
    ('explore_view_observation', dict(capture_index=False)),
    ('explore_side_completion', dict(coverage=coverage(445))),
    ('explore_side_completion', dict(top_accepted=1)),
    ('explore_side_completion', dict(last_integrated_stamp_ns=20)),
    ('explore_side_completion', dict(settled_stamp_ns=10)),
    ('explore_side_completion', dict(executed_views=0)),
    ('explore_side_completion', dict(executed_views=True)),
    ('explore_side_completion', dict(release_stamp_ns=6)),
    ('explore_side_completion', dict(source=asdict(source(20)))),
    ('explore_acquisitions', dict(captures=[])),
    ('explore_acquisitions', dict(captures=[dict(source=asdict(source(20)), lease_attempts=1, receipt=None)])),
    ('explore_acquisitions', dict(settled_stamp_ns=19)),
    ('explore_motion_outcome', dict(success=False)),
    ('settle_sample', dict(stamp_ns=21)),
    ('released_geometry_evidence', dict(baseline_source=asdict(source(9)))),
])
def test_conflicting_receipts(name, change):
    rows = history()
    dict(rows)[name].update(change)
    with pytest.raises(ValueError):
        check(rows)


@pytest.mark.parametrize('name', ['observed_release', 'explore_side_completion', 'explore_view_observation',
                                  'explore_coverage', 'explore_acquisitions', 'released_geometry_evidence'])
def test_missing_receipt(name):
    rows = history()
    rows.pop(max(i for i, (kind, _) in enumerate(rows) if kind == name))
    with pytest.raises(ValueError):
        judge._saturation_coverage(rows, dict(operation_post_place_views='3', post_place_min_coverage_ratio='.6'),
                                   source(21))


def settled_history(folder, fault):
    from luggage_msgs.srv import VacuumCommandV2
    from luggage_planning.joint_operation.settled_geometry import qualify_settled_geometry
    from luggage_planning.joint_operation.spatial_error_policy import SpatialErrorPolicy, phase_geometry_parameters
    from rclpy.serialization import serialize_message
    from test_settled_geometry_qualification import fixture
    from uld_occ_observer.msg import SnapshotIdentity, ValidityStamp
    from uld_occ_observer.srv import ApplyCargoStateV2, ReadCargoGeometry

    plan = SimpleNamespace(plan_digest='1'*64, request_id='synthetic')
    previous, observed, temporal, _ = fixture(clear_x=5)
    previous = replace(previous, geometry=replace(previous.geometry,
                       object_id='joint-operation-placed:'+plan.plan_digest))
    measured = observed.source = source(21)
    observed.volume = replace(observed.volume, source=measured, cargo_geometry_json=(previous.state_json(),))
    temporal.receipts[0].sensor_id = 'livox'
    temporal.receipts[0].input_stamp_ns = 20
    policy = phase_geometry_parameters('canonical', 'builtin_1cm')['settled_geometry_policy_file']
    result = qualify_settled_geometry(previous, observed, temporal,
        SpatialErrorPolicy.load(policy).bind(measured, temporal), top_accepted=True)
    assert result.qualified
    cargo = result.authority
    final = replace(source(23), map_revision=9, content_sha256='c'*64)

    def identity(src):
        return SnapshotIdentity(epoch=int(src.epoch), map_revision=src.map_revision, geometry_hash=src.geometry_hash,
            config_digest=src.config_digest, clock_domain=src.clock_domain, observed_revision=src.observed_revision,
            last_integrated_stamp_ns=src.last_integrated_stamp_ns)

    def readback(src, body):
        return ReadCargoGeometry.Response(status='OK', identity=identity(src), geometry_json=[body.state_json()],
                                         validity=ValidityStamp(epoch=1, state='VALID', generation=1))

    def transition(body, revision):
        return dict(authority=json.loads(body.state_json()), state_digest=body.state_digest(), map_revision=revision,
                    phase=body.geometry.phase, event_id=plan.plan_digest+':'+body.geometry.phase)

    records = []
    def emit(name, value):
        raw = (json.dumps(value, sort_keys=True, separators=(',', ':')).encode()
               if isinstance(value, dict) else serialize_message(value))
        path = folder/f'{len(records):05d}_{name}{".json" if isinstance(value, dict) else ""}.gz'
        stored = gzip.compress(raw)
        path.write_bytes(stored)
        records.append(dict(file=path.name, encoding='gzip', bytes=len(raw), sha256=judge.sha256(raw),
                            stored_bytes=len(stored), stored_sha256=judge.sha256(stored)))

    rows = history()
    _, release = rows.pop()
    release.update(static_geometry_admitted_under_policy=True, spatial_basis='engineering_assumption',
                   temporal_evidence=dict(qualified=True, window_sha256=temporal.window_sha256))
    emit('confirm_release_response', VacuumCommandV2.Response(success=True))
    emit('cargo_geometry_transition', transition(previous, 6))
    for name, row in rows:
        if name == 'observed_release' and not row['final']:
            emit('read_cargo_geometry_response', readback(source(10), previous))
        if name == 'explore_acquisitions' and row['settled_stamp_ns'] == 20:
            emit('read_cargo_geometry_response', readback(measured, previous))
        emit(name, row)
    settled = transition(cargo, 8)
    proof = json.dumps(result.proof, sort_keys=True, separators=(',', ':'))
    request = ApplyCargoStateV2.Request(expected_epoch=1, geometry_hash=measured.geometry_hash,
        config_digest=measured.config_digest, event_id=settled['event_id'], expected_map_revision=7,
        expected_previous_state_digest=previous.state_digest(), shrink_proof_json=proof,
        update_json=json.dumps(cargo.update_record(plan.plan_digest)))
    reply = ApplyCargoStateV2.Response(status='OK', identity=identity(replace(measured, map_revision=8)))
    if fault == 'proof':
        request.shrink_proof_json += ' '
    elif fault == 'revision':
        request.expected_map_revision -= 1
    elif fault == 'owner':
        reply.identity.epoch += 1
    elif fault == 'refused':
        reply.status = 'SETTLED_PROOF_MAP_REVISION_CHANGED'
    elif fault == 'source':
        release['observed_source'] = asdict(final)
    emit('settled_geometry_proof', result.proof)
    emit('apply_cargo_geometry_request', request)
    emit('apply_cargo_geometry_response', reply)
    emit('cargo_geometry_transition', settled)
    emit('settled_geometry_qualification', dict(qualified=fault != 'qualification',
         authority=settled['authority'], qualification_id=cargo.geometry.qualification_id))
    emit('released_geometry_evidence', release)
    emit('read_cargo_geometry_response', readback(final, previous if fault == 'readback' else cargo))
    (folder/'manifest.json').write_text(json.dumps(dict(phase='COMPLETE', motion_owned=False,
                                                       may_have_payload=False, records=records)))
    return folder, plan, final, settled, release


def test_qualified_publication_keeps_earlier_top_source_before_recapture(tmp_path):
    args = settled_history(tmp_path, None)
    with pytest.raises(ValueError, match='CARGO_RELEASE_SOURCE'):
        judge.prior_box_commit(*args)
    cargo, measured = judge.prior_box_commit(*args, saturation=True)
    assert cargo.geometry.phase == 'settled' and measured == source(21)
    profile = dict(operation_post_place_views='3', post_place_min_coverage_ratio='.6')
    assert judge._saturation_coverage(judge._coverage_records(tmp_path), profile, measured)['observed_ratio'] == 446/560
    with pytest.raises(ValueError):
        judge._saturation_coverage(judge._coverage_records(tmp_path), profile, args[2])


@pytest.mark.parametrize('fault', ['proof', 'revision', 'owner', 'refused', 'source', 'qualification', 'readback'])
def test_settled_requires_accepted_publication_of_the_proven_release(tmp_path, fault):
    with pytest.raises(ValueError):
        judge.prior_box_commit(*settled_history(tmp_path, fault), saturation=True)
