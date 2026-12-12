"""Synthetic H4 controls using H2 evidence, C1 maps and H3's exact event fixture."""
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

import pytest
from rclpy.serialization import serialize_message

from luggage_mapping import observer
from luggage_msgs.srv import PrepareJointOperationV2
from luggage_planning.deploy.manual_handoff import source_receipt, write_handoff
from luggage_planning.deploy.site_session import MAP, PLAN, SESSION, canonical, digest, fields
from packing_case_export import synthetic_snapshot, write_snapshot
import packing_site_session as site
from test_pe_h3_cycle import events, loaded


def measured(name, revision):
    assemble = observer.assemble_snapshot

    def capture(config, identity, *args, **kwargs):
        identity.update(map_revision=revision, observed_revision=revision + 2,
                        last_integrated_stamp_ns=revision * 1_000_000_000)
        return assemble(config, identity, *args, **kwargs)

    with patch.object(observer, 'assemble_snapshot', capture):
        return synthetic_snapshot(name)


def dump_rows(root, rows):
    (root / 'events.jsonl').write_bytes(b''.join(canonical(r) + b'\n' for r in rows))


def recording(root, mode='floor'):
    root.mkdir()
    rows = []
    first = 'free' if mode == 'floor' else 'flat'
    maps = [measured(name, 7 + i) for i, name in enumerate((first, 'below', 'above'))]
    session = dict(owner_id='a'*32, session_id='test-' + mode, operator_id='test-operator')
    instance = 'test-instance'
    for index in (1, 2):
        folder = root / str(index)
        before, after = maps[index-1:index+1]
        base = source_receipt(before.source)
        req = PrepareJointOperationV2.Request(request_id=f'request-{index}',
            expected_map_epoch=base['epoch'], expected_map_revision=base['revision'],
            geometry_hash=base['geometry_hash'], robot_state_stamp_valid=True,
            robot_state_stamp_ns=base['stamp_ns'], observation_id=f'obs-{index}', generation=index)
        req.detection.id = f'box-{index}'
        control = dict(**session, epoch=base['epoch'], empty_confirmed=True,
                       operator_confirmed=True, manual_control_exited=True,
                       challenge_id=f'preview-{index}', issued_ns=base['stamp_ns'])
        artifacts = {'control.json': canonical(control), 'prepare.cdr': serialize_message(req),
                     'prepared.cdr': b'fixture', 'checked.cdr': b'fixture', 'scene.cdr': b'fixture'}
        info = dict(**session, **base, status='PREVIEW_READY', calibration_sha256='b'*64,
                    arrival_id=req.detection.id, request_id=req.request_id, observation_id=req.observation_id,
                    certificate_id=f'cert-{index}', plan_digest=f'plan-{index}', generation=index,
                    placement_mode=mode)
        handoff = write_handoff(folder/'handoff', info, before, artifacts)
        if index == 1:
            (root/'session.json').write_bytes(canonical(dict(instance_id=instance, box_count=2, **fields(handoff, *SESSION))))
        write_snapshot(folder/'after', after, session=info['session_id'], tick=index,
                       case_id=req.request_id, scene=dict(fixture='T'))
        pose = dict(translation=[0., 0., .8], quaternion_xyzw=[0., 0., 0., 1.])
        effects = dict(**fields(info, *SESSION, *PLAN), receipt_id=loaded(index).receipt_id,
                       post_map=fields(source_receipt(after.source), *MAP), release_world=pose,
                       settled_world=pose, support_id='fixture', joints_rad=[0.]*6,
                       returned=True, support_confirmed=True, settled=True, neighbors_unchanged=True)
        (folder/'effects.json').write_bytes(canonical(effects))
        envelope = dict(instance_id=instance, session_id=info['session_id'], owner_id=info['owner_id'])
        for i, event in enumerate(events(index, base['revision'], base['epoch'])):
            ns = base['stamp_ns'] + (i+1)*10 if i < 3 else after.source.last_integrated_stamp_ns + i
            row = dict(**envelope, stamp_ns=ns, event=type(event).__name__, data=asdict(event))
            if row['event'] == 'Executed':
                binding = dict(**fields(info, *SESSION, *PLAN, *MAP),
                               challenge_id=f'confirm-{index}', instance_id=instance)
                confirmation = dict(**binding, handoff_sha256=digest(handoff), manual_control_exited=True,
                                    operator_confirmed=True, empty_confirmed=True, action='ExecuteJointOperationV2',
                                    issued_ns=ns-6, expires_ns=ns+5)
                rows.append(dict(**envelope, event='Confirmed', stamp_ns=ns-5, data=confirmation))
                row['dispatch'] = dict(**binding, dispatch_ns=ns-1)
            if row['event'] == 'Recorded':
                row['receipt'] = asdict(loaded(index))
            rows.append(row)
    dump_rows(root, rows)
    return rows


def command(*args, code=0):
    result = subprocess.run([sys.executable, str(Path(site.__file__)), *args],
                            capture_output=True, text=True, timeout=20)
    assert result.returncode == code, (result.stdout, result.stderr)
    value = json.loads(result.stdout)
    assert value['authorized'] is False and value['execute_requests'] == 0
    return value


@pytest.mark.parametrize('mode', ['floor', 'stack'])
def test_cli_preview_replay_and_independent_inspection(tmp_path, mode):
    src, dest = tmp_path/'src', tmp_path/'out'
    recording(src, mode)
    preview = command(src/'1/handoff')
    assert preview['current']['placement_mode'] == mode and preview['map']['revision'] == 7
    assert not dest.exists()
    result = command('--recording', src, '--out', dest)
    assert result == command('--inspect', dest)
    assert result['ledger']['loaded_indices'] == [1, 2]
    assert len(json.loads((dest/'timings.json').read_text())['receipt_to_index_ns']) == 2
    (dest/'1/before/map.npz').write_bytes(b'truncated')
    assert command('--inspect', dest, code=2)['replayable'] is False


@pytest.mark.parametrize('fault', ['expired', 'expired_dispatch', 'wrong_box', 'duplicate', 'restart',
    'other_operator', 'other_owner', 'wrong_plan', 'missing', 'missing_map', 'wrong_receipt', 'reused',
    'map_reset', 'held', 'generation', 'old_preview', 'missing_return', 'negative_confirmation', 'short_prefix'])
def test_confirmation_and_stream_fail_closed(tmp_path, fault):
    src, dest = tmp_path/'src', tmp_path/'out'
    rows = recording(src)
    if fault == 'expired': rows[2]['data']['expires_ns'] = rows[2]['stamp_ns']
    if fault == 'expired_dispatch': rows[2]['data']['expires_ns'] = rows[3]['dispatch']['dispatch_ns']
    if fault == 'wrong_box': rows[2]['data']['arrival_id'] = 'box-2'
    if fault == 'duplicate': rows.insert(3,rows[2])
    if fault == 'restart': rows[3]['instance_id'] = 'next-run'
    if fault == 'other_operator': rows[2]['data']['operator_id'] = 'unknown'
    if fault == 'other_owner': rows[3]['dispatch']['owner_id'] = 'other-gid'
    if fault == 'wrong_plan': rows[9]['data']['plan_digest'] = 'plan-1'
    if fault == 'missing': del rows[2]
    if fault == 'short_prefix': del rows[7:]
    if fault == 'missing_map': del rows[4:]
    if fault == 'wrong_receipt': rows[6]['receipt']['receipt_id'] = 'other'
    if fault == 'reused': rows[9]['data']['challenge_id'] = rows[10]['dispatch']['challenge_id'] = 'confirm-1'
    if fault == 'map_reset': rows[8]['data']['revision'] = 7
    if fault == 'held': rows[3]['data']['empty'] = False
    if fault == 'generation': rows[3]['dispatch']['generation'] = 2
    if fault == 'old_preview': rows[2]['data']['challenge_id'] = 'preview-1'
    if fault == 'missing_return': del rows[5]
    if fault == 'negative_confirmation': rows[2]['data']['operator_confirmed'] = False
    dump_rows(src, rows)
    with pytest.raises((ValueError, RuntimeError)):
        site.export(src, dest)
    assert not (dest/'index.json').exists()
    assert json.loads((dest/'failure.json').read_text())['replayable'] is False
    assert not (dest/'2/result.json').exists()
    with pytest.raises(ValueError, match='INCOMPLETE'):
        site.inspect(dest)


def test_interrupted_publication_and_hu_no_preview(tmp_path, monkeypatch):
    src, dest = tmp_path/'src', tmp_path/'out'
    recording(src)
    def interrupt(*args):
        raise KeyboardInterrupt
    monkeypatch.setattr(site.archive, 'complete', interrupt)
    with pytest.raises(KeyboardInterrupt):
        site.export(src, dest)
    assert (dest/'2/result.json').exists()
    assert command('--inspect', dest, code=2)['replayable'] is False
    (src/'1/handoff.revoked').touch()
    assert command(src/'1/handoff', code=2)['reason'] == 'PREVIEW_REVOKED'


def test_optional_research_recheck_does_not_authorize_or_replace_site_review():
    reference = dict(settle_s=5., tail_duration_s=.5, tail_linear_peak_m_s=.02,
                     tail_angular_peak_rad_s=.05, target_error_m=.02, tilt_deg=5.,
                     neighbor_translation_m=.01, neighbor_rotation_deg=3., support=True, contained=True)
    assert site.research_metrics(reference)['status'] == 'pass'
    assert site.research_metrics(dict(reference, tail_duration_s=.49))['status'] == 'not_evaluated'
    assert site.research_metrics(None)['status'] == 'not_evaluated'
    assert site.research_metrics(dict(reference, neighbor_rotation_deg=3.1)) == dict(
        status='fail', failures=['neighbor_rotation_deg'])
