#!/usr/bin/python3
"""Preview H2 or check recorded H3 effects. No connection to an execution port."""
import argparse
import json
import os
from pathlib import Path
import sys
from time import perf_counter_ns

from luggage_planning.deploy import site_archive as archive
from luggage_planning.deploy.site_session import (
    SESSION, SiteReplay, canonical, digest, fields, identity, preview, positive, require_fields, research_metrics,
)

if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from packing_case_export import read_snapshot, write_snapshot
from research.packing_newton.cases import read_case


def load_handoff(folder):
    from luggage_planning.deploy.manual_handoff import read_handoff, read_snapshot as capture
    return read_handoff(folder), capture(folder)


def source_fields(source):
    if source.producer != 'observer' or source.initialization_id or source.verified_empty_sha256:
        raise ValueError('OBSERVED_ONLY_SNAPSHOT_REQUIRED')
    return dict(epoch=source.epoch, geometry_hash=source.geometry_hash, scene_revision=source.scene_revision,
                revision=source.map_revision, content_sha256=source.content_sha256,
                stamp_ns=source.last_integrated_stamp_ns, observed_revision=source.observed_revision)


def checked_handoff(folder):
    handoff, snapshot = load_handoff(folder)
    preview(handoff)
    require_fields(handoff, source_fields(snapshot.source), 'HANDOFF_SOURCE_MISMATCH')
    control = archive.read_json(folder / 'control.json')
    require_fields(control, fields(handoff, 'session_id', 'operator_id', 'owner_id', 'epoch'),
                   'HANDOFF_CONTROL_MISMATCH')
    if any(control[k] is not True for k in ('operator_confirmed', 'manual_control_exited', 'empty_confirmed')):
        raise ValueError('H2_CONTROL_NOT_RELEASED')
    positive(control['issued_ns'])
    return handoff, snapshot, identity(control['challenge_id'])


def pre_case(folder, dest, handoff, snapshot, index, *, writing):
    """Preserve the H2 request CDR. Never fill absent inputs from physical references."""
    from luggage_msgs.srv import PrepareJointOperationV2
    from rclpy.serialization import deserialize_message

    cdr = (folder / 'prepare.cdr').read_bytes()
    request = deserialize_message(cdr, PrepareJointOperationV2.Request)
    require_fields(handoff, dict(request_id=request.request_id, arrival_id=request.detection.id,
                                 observation_id=request.observation_id, generation=request.generation),
                   'H2_REQUEST_MISMATCH')
    robot = dict(joints_rad=list(request.start_joints), stamp_ns=request.robot_state_stamp_ns)
    if not request.robot_state_stamp_valid or robot['stamp_ns'] <= 0:
        raise ValueError('JOINT_OBSERVATION_REQUIRED')
    if writing:
        write_snapshot(dest, snapshot, case_id=request.request_id, session=handoff['session_id'],
                       tick=index, scene=fields(handoff, 'scene_revision', 'calibration_sha256'),
                       robot_state=robot, prepare_request_cdr=cdr,
                       measurement=fields(handoff, 'arrival_id', 'observation_id', 'generation'),
                       budget=dict(budget_s=request.budget_s, candidate_limit=request.candidate_limit))
        for path in dest.iterdir():
            with path.open('rb') as stream:
                os.fsync(stream.fileno())
    case = read_case(dest)
    if (case.prepare_request_cdr != cdr or read_snapshot(dest) != snapshot
            or case.metadata['inputs']['robot_state'] != robot):
        raise ValueError('C1_PREVIEW_MISMATCH')
    require_fields(case.metadata, dict(case_id=request.request_id, session=handoff['session_id'],
                                       tick=index), 'C1_PREVIEW_IDENTITY_MISMATCH')
    return archive.read_json(dest / 'manifest.json')['sha256']


def post_case(path, handoff, snapshot, index):
    from luggage_mapping.source import source_lifecycle_progress

    case = read_case(path)
    require_fields(case.metadata, dict(session=handoff['session_id'], tick=index,
                                       case_id=handoff['request_id']), 'C1_POST_IDENTITY_MISMATCH')
    source = read_snapshot(path).source
    if not source_lifecycle_progress(snapshot.source, source):
        raise ValueError('C1_MAP_LIFECYCLE_CHANGED')
    return source_fields(source), archive.read_json(path / 'manifest.json')['sha256']


def replay(root, *, writing):
    recorded = root / 'recording'
    start = archive.read_json(recorded / 'session.json')
    initial, _, _ = checked_handoff(recorded / '1' / 'handoff')
    require_fields(initial, fields(start, *SESSION), 'RECORDED_HANDOFF_MISMATCH')
    transitions, boxes, times = [], [], []
    session = SiteReplay(initial, start['instance_id'], transitions.append)
    index = 0
    with (recorded / 'events.jsonl').open('rb') as stream:
        for raw in stream:
            row = json.loads(raw)
            name = row['event']
            if not index and name != 'Arrived':
                raise ValueError('NEW_ARRIVAL_REQUIRED')
            extra = {}
            if name == 'Arrived':
                index += 1
                folder = recorded / str(index)
                box = root / str(index)
                if writing:
                    box.mkdir()
                handoff, snapshot, challenge = checked_handoff(folder / 'handoff')
                if challenge in session.used:
                    raise ValueError('REUSED_PREVIEW_CHALLENGE')
                session.used.add(challenge)
                extra['handoff'] = handoff
                before = pre_case(folder / 'handoff', box / 'before', handoff, snapshot, index,
                                  writing=writing)
            elif name == 'Observed':
                extra['after'], post_digest = post_case(folder / 'after', handoff, snapshot, index)
            elif name == 'Returned':
                effects = archive.read_json(folder / 'effects.json')
                extra['effects'] = effects
            elif name == 'Recorded':
                began = perf_counter_ns()
            session.accept(row, **extra)
            if name == 'Recorded':
                result = dict(index=index, preview=preview(handoff), before=before, after=post_digest,
                              effects_sha256=digest(effects), receipt=row['receipt'],
                              research=research_metrics(effects.get('research')),
                              transitions=transitions.copy())
                path = box / 'result.json'
                if writing:
                    archive.publish(path, result)
                    times.append(perf_counter_ns() - began)
                elif canonical(archive.read_json(path)) != canonical(result):
                    raise ValueError('SITE_RESULT_DIVERGED')
                boxes.append(dict(index=index, request_id=handoff['request_id'], sha256=digest(result)))
                transitions.clear()
    ledger = session.finish()
    if index != positive(start['box_count']):
        raise ValueError('RECORDED_BOX_COUNT_MISMATCH')
    if writing:
        archive.publish(root / 'timings.json', dict(receipt_to_index_ns=times))
    return dict(mode='offline', authorized=False, execute_requests=0, replayable=True,
                scope='RECORDED_H3_EVENTS', boxes=boxes, ledger=ledger)


def export(recording, out):
    if out.resolve().is_relative_to(recording.resolve()):
        raise ValueError('OUTPUT_INSIDE_RECORDING')
    out.mkdir(parents=True, exist_ok=False)
    try:
        archive.copy_recording(recording, out / 'recording')
        result = replay(out, writing=True)
        archive.complete(out, result)
    except Exception as exc:
        archive.publish(out / 'failure.json', dict(reason=str(exc), replayable=False))
        raise
    return result


def inspect(root):
    expected = archive.verified_index(root)
    actual = replay(root, writing=False)
    if canonical(expected) != canonical(actual):
        raise ValueError('SITE_REPLAY_DIVERGED')
    return actual


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('handoff', nargs='?', type=Path, help='H2 preview directory (default)')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--recording', type=Path, help='offline event directory to export')
    group.add_argument('--inspect', type=Path, help='recheck an exported session')
    parser.add_argument('--out', type=Path, help='new export directory')
    args = parser.parse_args(argv)
    if sum(bool(v) for v in (args.handoff, args.recording, args.inspect)) != 1 or bool(args.out) != bool(args.recording):
        parser.error('choose HANDOFF, --recording DIR --out DIR, or --inspect DIR')
    try:
        if args.recording:
            result = export(args.recording, args.out)
        elif args.inspect:
            result = inspect(args.inspect)
        else:
            result = preview(checked_handoff(args.handoff)[0])
        print(canonical(result).decode())
        return 0
    except Exception as exc:
        print(canonical(dict(status='REFUSED', reason=str(exc), replayable=False,
                             authorized=False, execute_requests=0)).decode())
        return 2


if __name__ == '__main__':
    sys.exit(main())
