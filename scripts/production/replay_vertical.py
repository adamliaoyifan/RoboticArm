"""Replay one frozen observed box through the installed kernel and ValidateRouteV2.

The elapsed interval starts at kernel submission. No issuance, execution or
latest-map validation is implied by a successful native reply.
"""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import time

from ament_index_python.packages import get_package_prefix
from rclpy.serialization import deserialize_message, serialize_message
import yaml

from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.evidence import atomic_bytes, atomic_json, sha256
from luggage_decision_tools.live import checked_route, policy_fields, selected_vertical
from luggage_decision_tools.native_runtime import NativeCertificateRuntime
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation.contracts import OperationIdentity


def frozen_input(root, index):
    # Never reuse a captured output path or a historical installation.
    records = []
    for path in sorted(root.glob('*/identity.json')):
        identity = OperationIdentity(**json.loads(path.read_bytes())['operation'])
        records.append((identity.observation_stamp_ns, path.parent, identity))
    if not 1 <= index <= len(records) or len({r[0] for r in records}) != len(records):
        raise ValueError('AMBIGUOUS_OR_MISSING_BOX')
    _, folder, identity = sorted(records)[index-1]
    payload = json.loads((folder/'input.json').read_bytes())
    scene = folder/'scene.cdr'
    if (payload['operation'] != 'decide' or len(payload['boxes']) != 1
            or payload['request_id'] != identity.request_id
            or payload['observation_identity'] != identity.observation_id
            or payload['model_sha256'] != identity.model_sha256
            or payload['scene_sha256'] != sha256(scene.read_bytes())):
        raise ValueError('FROZEN_INPUT_MISMATCH')
    payload['scene_cdr_path'] = str(scene)
    return payload, identity, folder


def check_response(request, response, model):
    if (response.result != 0 or not response.all_valid or response.model_sha256 != model
            or response.request_id != request.request_id
            or response.scene_digest != request.scene_digest
            or response.route_digest != request.route_digest
            or len(request.legs) != 6 or len(response.leg_results) != 6
            or not all(v.valid and v.edge_id == leg.edge_id and
                       v.n_samples == leg.n_samples == v.first_invalid_sample > 0
                       for leg, v in zip(request.legs, response.leg_results))):
        raise ValueError('NATIVE_VERDICT_MISMATCH')
    return sum(leg.n_samples for leg in request.legs)


def replay(core, native, payload, identity, folder, policy):
    folder.mkdir()
    route, motion = folder/'draft.cdr', folder/'motion.cdr'
    started = time.monotonic()
    deadline = started + 10.
    query = dict(payload, draft_path=str(route), motion_path=str(motion),
                 request_start_steady_s=started)
    result = core.call(query, deadline=deadline)
    kernel_s = time.monotonic() - started
    atomic_json(folder/'result.json', result)
    attempts = result.get('attempts', [])
    row = dict(reason=result.get('reason'), attempts=len(attempts), kernel_s=kernel_s,
               native_valid=False, failures=dict(Counter(a['reason'] for a in attempts
                                                         if a.get('completed_legs') != 6)))
    if result.get('complete') is not True:
        return row
    raw = route.read_bytes()
    checked_route(raw, result, identity, query['scene_sha256'], motion=motion.read_bytes())
    request = deserialize_message(raw, ValidateRouteV2.Request)
    if len(request.load_state_scenes) != 3:
        raise ValueError('MISSING_LOAD_STATES')
    selected_vertical(policy, result)
    response, rpc_s = native.call(request, timeout_s=deadline-time.monotonic())
    reply = serialize_message(response)
    atomic_bytes(folder/'response.cdr', reply)
    samples = check_response(request, response, identity.model_sha256)
    row.update(native_valid=True, samples=samples, rpc_s=rpc_s, evidence_sha256=sha256(raw+reply),
               chosen=result['selected'].get('chosen_vertical'), reason='NATIVE_VALID')
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', type=Path, required=True)
    parser.add_argument('--box-index', type=int, required=True)
    parser.add_argument('--profile-config', type=Path, required=True)
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.repeat < 1 or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not os.environ.get('ROS_DOMAIN_ID'):
        parser.error('Requires positive repeat count, ROS_LOCALHOST_ONLY=1 and a dedicated ROS_DOMAIN_ID')
    root = args.case.resolve()/'runtime/prepare/cpp'
    payload, identity, folder = frozen_input(root, args.box_index)
    urdf, srdf = root/'robot.urdf', root/'robot.srdf'
    if sha256(urdf.read_bytes()+srdf.read_bytes()) != identity.model_sha256:
        raise ValueError('MODEL_MISMATCH')
    runtime = yaml.safe_load(args.profile_config.read_bytes())['runtime']
    if runtime.get('operation_cpp_decision') is not True:
        raise ValueError('CPP_PROFILE_REQUIRED')
    from luggage_planning.joint_operation.vertical_policy import resolve_runtime_policy
    policy = resolve_runtime_policy(runtime)
    if policy.collision.collision_margin_m or policy.collision.vertical_collision_margin_m:
        raise ValueError('REPLAY_REQUIRES_ORIGINAL_OCC_MARGINS')
    if 'vertical_policy' in payload and payload.get('policy_digest') != policy.digest:
        raise ValueError('REPLAY_POLICY_MISMATCH')
    payload.update(policy_fields(policy))
    if policy.vertical.mode == 'legacy':
        policy = None
    out = args.output.resolve()
    out.mkdir(parents=True)
    prefix = Path(get_package_prefix('luggage_decision_core')).parent
    atomic_json(out/'inputs.json', dict(prefix=str(prefix), profile_sha256=sha256(args.profile_config.read_bytes()),
                files={p.name:sha256(p.read_bytes()) for p in
                       (folder/'identity.json', folder/'input.json', folder/'scene.cdr', urdf, srdf)},
                box=payload['boxes'][0]['id'], source=str(folder), policy=payload.get('policy_digest')))
    rows = []
    with NativeCertificateRuntime(prefix, out/'native', urdf.read_text(), srdf.read_text()) as native, \
            CoreClient(prefix, out/'kernel', urdf=urdf, srdf=srdf) as core:
        for i in range(0 if args.repeat > 1 else 1, args.repeat+1):
            start = time.monotonic()
            try:
                row = replay(core, native, payload, identity, out/f'run-{i:03d}', policy)
            except (TimeoutError, RuntimeError, ValueError) as error:
                row = dict(native_valid=False, reason=str(error))
            row.update(elapsed_s=time.monotonic()-start, warmup=i == 0)
            row['passed'] = row['native_valid'] and row['elapsed_s'] <= 10.
            atomic_json(out/f'metrics-{i:03d}.json', row)
            print(json.dumps(row), flush=True)
            if i:
                rows.append(row)
            if core.process is None or core.process.poll() is not None or native.process.poll() is not None:
                break
    elapsed = sorted(r['elapsed_s'] for r in rows)
    report = dict(scope='kernel_and_native_only', requested=args.repeat, completed=len(rows),
                  passed=sum(r['passed'] for r in rows),
                  p95_s=elapsed[math.ceil(.95*len(rows))-1] if elapsed else None)
    atomic_json(out/'summary.json', report)
    return int(report['passed'] != args.repeat)


if __name__ == '__main__':
    raise SystemExit(main())
