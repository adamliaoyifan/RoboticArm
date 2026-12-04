"""Freeze measured preparation inputs; no fabricated map or suction samples.

This is an offline fixture, not a live map/observation lease. Original RPC
identities and responses remain evidence; a future replay must create its own
retention/issuance identity. Payloads are content addressed once per bundle.
"""
import argparse
import gzip
import json
from pathlib import Path

from connection_replay_inputs import boundary_bytes, digest
from connection_model_resources import model_resources


BOUNDARIES = {
    'prepare_request', 'prepare_response', 'domain_admission_input',
    'observation_retain_request', 'observation_retain_response',
    'observer_get_snapshot_request', 'observer_get_snapshot_response',
    'observer_read_surface_request', 'observer_read_surface_response',
    'observer_read_cells_request', 'observer_read_cells_response',
    'read_cargo_geometry_request', 'read_cargo_geometry_response',
    'scene_request', 'scene_response', 'atlas_activation', 'search_configuration',
}


def freeze(run, destination):
    from luggage_msgs.srv import PrepareJointOperationV2
    from luggage_msgs.msg import SuctionTopDomainV2
    from rclpy.serialization import deserialize_message

    destination.mkdir(parents=True, exist_ok=False)
    (destination/'payloads').mkdir()
    inventory = {}

    def store(raw, suffix):
        identity = digest(raw)
        relative = 'payloads/'+identity+suffix+'.gz'
        if relative not in inventory:
            data = gzip.compress(raw, compresslevel=1, mtime=0)
            (destination/relative).write_bytes(data)
            inventory[relative] = dict(sha256=identity, bytes=len(raw),
                stored_sha256=digest(data), stored_bytes=len(data))
        return relative

    runtime = run/'runtime'
    launch_raw = (runtime/'launch.json').read_bytes()
    launch = json.loads(launch_raw)
    report = dict(schema='preparation-replay-inputs-v1', source=str(run),
        scope='Frozen measured input experiment only; no live observation or execution authorization.',
        capture_complete=False, cases=[], errors=[], payload_inventory=inventory,
        launch=store(launch_raw, '.launch.json'), configurations=[])
    try:
        urdf, srdf = (runtime/'robot.urdf').read_bytes(), (runtime/'robot.srdf').read_bytes()
        if digest(urdf+srdf) != launch['model_sha256']:
            raise ValueError('PREPARATION_MODEL_HASH_MISMATCH')
        report.update(urdf=store(urdf, '.urdf'), srdf=store(srdf, '.srdf'),
            model_sha256=digest(urdf+srdf), model_resources=model_resources(urdf))
        files = [Path(launch['resolved']['scene_tf_config']),
            Path(launch['map_owner']['geometry_file']), Path(launch['map_owner']['config_file'])]
        files.extend(Path(value) for key,value in launch['operation_atlas']['parameters'].items()
                     if key != 'atlas_mode' and value)
        for path in dict.fromkeys(files):
            raw = path.read_bytes()
            report['configurations'].append(dict(original=str(path), sha256=digest(raw),
                payload=store(raw, '.config')))
        journal = runtime/'prepare/boundaries.jsonl'
        journal_raw = journal.read_bytes()
        report['journal_sha256'] = digest(journal_raw)
        case = None
        for line in journal_raw.splitlines():
            row = json.loads(line)
            if row['boundary'] not in BOUNDARIES:
                continue
            raw = boundary_bytes(journal.parent, row)
            boundary = dict(boundary=row['boundary'], original_file=row['file'],
                sha256=digest(raw), monotonic_ns=row['monotonic_ns'], payload=store(raw, '.cdr'))
            if row['boundary'] == 'prepare_request':
                if case is not None:
                    raise ValueError('PREPARATION_REQUEST_WITHOUT_TERMINAL_RESPONSE')
                request = deserialize_message(raw, PrepareJointOperationV2.Request)
                stamp = request.detection.header.stamp
                case = dict(request_id=request.request_id, box_id=request.detection.id,
                    generation=int(request.generation), stamp_ns=int(stamp.sec)*10**9+stamp.nanosec,
                    observation_id=request.observation_id, budget_s=request.budget_s, boundaries=[])
                report['cases'].append(case)
            if case is not None:
                case['boundaries'].append(boundary)
                if row['boundary'] == 'domain_admission_input':
                    domain = deserialize_message(raw,SuctionTopDomainV2)
                    if (domain.box_id,domain.generation) != (case['box_id'],case['generation']):
                        raise ValueError('PREPARATION_DOMAIN_IDENTITY_MISMATCH')
                    case['instance_id'] = domain.instance_id
            if row['boundary'] == 'prepare_response':
                if case is None:
                    raise ValueError('PREPARATION_RESPONSE_WITHOUT_REQUEST')
                response = deserialize_message(raw, PrepareJointOperationV2.Response)
                case.update(original_success=response.success, original_reason=response.reason)
                case = None
        if case is not None or not report['cases']:
            raise ValueError('INCOMPLETE_PREPARATION_CASES')
        selections = {}
        for path in sorted((run/'suction_inputs').glob('case-*/record.json')):
            raw = path.read_bytes(); record = json.loads(raw)
            key = (record['identity'][0], int(record['identity'][1]), int(record['stamp_ns']))
            if key in selections:
                raise ValueError('AMBIGUOUS_MEASURED_SUCTION_CAPTURE')
            arrays = path.with_name('inputs.npz').read_bytes()
            selections[key] = dict(record=store(raw, '.suction.json'), arrays=store(arrays, '.npz'),
                original_record=str(path), original_arrays=str(path.with_name('inputs.npz')))
        for case in report['cases']:
            key = (case.get('instance_id'),case['generation'],case['stamp_ns'])
            if key not in selections:
                raise ValueError('MISSING_EXACT_MEASURED_SUCTION_CAPTURE:'+repr(key))
            case['suction'] = selections[key]
            kinds = [row['boundary'] for row in case['boundaries']]
            for required in ('domain_admission_input','observation_retain_response',
                             'observer_get_snapshot_response','observer_read_surface_response',
                             'observer_read_cells_response','scene_response'):
                if required not in kinds:
                    raise ValueError('MISSING_PREPARATION_BOUNDARY:'+required)
        report['capture_complete'] = True
    except Exception as error:
        report['errors'].append(type(error).__name__+': '+str(error))
    (destination/'manifest.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--evidence',type=Path,required=True)
    args = parser.parse_args()
    result = freeze(args.run.resolve(),args.evidence.resolve())
    print(json.dumps(dict(cases=len(result['cases']),capture_complete=result['capture_complete'],
                         errors=result['errors'])))
    return 0 if result['capture_complete'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
