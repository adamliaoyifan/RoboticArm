"""Extract retained selection/accounting records without re-running selection."""
import argparse
import hashlib
import json
from pathlib import Path

from luggage_msgs.srv import PrepareJointOperationV2
from rclpy.serialization import deserialize_message


def extract(run):
    manifest = json.loads((run/'driver/manifest.json').read_text())
    completed = {b['plan_digest']: b['index'] for b in manifest['completed_boxes']}
    rows = []
    keep = {'incumbent', 'certified_hull_boundary_voxels', 'search_completion',
            'candidate_accounting', 'search_coverage', 'native_bound_stop'}
    for record in manifest['records']:
        if not record['file'].endswith('_prepare_response.cdr'):
            continue
        path = run/'driver'/record['file']
        raw = path.read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        assert digest == record['sha256']
        response = deserialize_message(raw, PrepareJointOperationV2.Response)
        trace = json.loads(response.trace_json)
        selected = response.plan.candidate_id
        rows.append(dict(source=str(path), source_sha256=digest,
            success=response.success, reason=response.reason, elapsed_s=response.elapsed_s,
            selected_candidate=selected, plan_digest=response.plan.plan_digest,
            completed_box_index=completed.get(response.plan.plan_digest),
            selected_boundary_counts=[r[2] for r in trace
                if r[0] == 'certified_hull_boundary_voxels' and r[1] == selected],
            trace_records=[r for r in trace if r[0] in keep]))
    return dict(scope=__doc__, run=str(run), preparations=rows,
                note='Raw score vectors keep the frozen product ordering; no reconstructed candidate verdict.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = extract(args.run)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps(dict(preparations=len(result['preparations']),
        completed=sum(r['completed_box_index'] is not None for r in result['preparations']))))
