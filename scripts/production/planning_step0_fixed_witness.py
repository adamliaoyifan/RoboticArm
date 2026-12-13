"""Recheck archived failing and successful routes with installed A/B validators."""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verdict(message):
    return dict(result=message.result, all_valid=message.all_valid, detail=message.detail,
        legs=[dict(edge=r.edge_id, valid=r.valid, reason=r.reason,
                   detail=r.detail) for r in message.leg_results])


def main():
    import rclpy
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_msgs.srv import ValidateRouteV2
    from connection_backend_replay import stop
    from connection_replay_inputs import boundary_bytes
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive', type=Path, required=True)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--a-install', type=Path, required=True)
    parser.add_argument('--b-install', type=Path, required=True)
    parser.add_argument('--archive-variant', default='B', choices=('B', 'A0'))
    parser.add_argument('--domain', type=int, default=224)
    args = parser.parse_args()
    args.evidence.mkdir(parents=True, exist_ok=False)
    os.sched_setaffinity(0, {10, 11})
    cases = []
    for seed in range(3):
        folder = args.archive / f'seed{seed}_{args.archive_variant}'
        pending, successes = None, []
        for text in (folder/'prepare/boundaries.jsonl').read_text().splitlines():
            row = json.loads(text)
            if row['boundary'] == 'certification_request':
                pending = row
            elif row['boundary'] == 'certification_response':
                response = deserialize_message(boundary_bytes(folder/'prepare', row), ValidateRouteV2.Response)
                item = dict(seed=seed, request=pending, response=row,
                            folder=str(folder), original=verdict(response))
                if response.all_valid:
                    successes.append(item)
                else:
                    cases.append(item)
        cases.append(successes[-1])
    report = dict(scope='fixed route validation only; no planner or execution',
                  cases=cases, variants={}, execution_authorized=False)
    target = args.evidence/'result.json'
    def save(): target.write_text(json.dumps(report, indent=2)+'\n')
    save()
    for label, prefix in [('A', args.a_install), ('B', args.b_install)]:
        executable = prefix/'luggage_planning/lib/luggage_planning/validate_route_node'
        params = args.archive/f'seed0_{args.archive_variant}/parameters.yaml'
        run = dict(executable=str(executable), sha256=sha(executable),
                   parameters_sha256=sha(params), responses=[], stopped=False)
        report['variants'][label] = run
        context = rclpy.context.Context()
        context.init(domain_id=args.domain)
        node = rclpy.create_node('step0_fixed_witness', context=context)
        executor = rclpy.executors.SingleThreadedExecutor(context=context)
        executor.add_node(node)
        client = node.create_client(ValidateRouteV2, '/validate_route_v2')
        log = (args.evidence/f'{label}.log').open('w')
        process = subprocess.Popen([str(executable), '--ros-args', '--params-file', str(params)],
            env=dict(os.environ, ROS_DOMAIN_ID=str(args.domain)), stdout=log, stderr=subprocess.STDOUT)
        try:
            if not client.wait_for_service(timeout_sec=30.):
                raise RuntimeError('validator readiness failed')
            for index, case in enumerate(cases):
                raw = boundary_bytes(Path(case['folder'])/'prepare', case['request'])
                query = deserialize_message(raw, ValidateRouteV2.Request)
                began = time.monotonic()
                future = client.call_async(query)
                executor.spin_until_future_complete(future, timeout_sec=15.)
                if not future.done():
                    raise RuntimeError('fixed witness RPC incomplete')
                result = future.result()
                output = serialize_message(result)
                name = f'{label}_{index:02d}_response.cdr.gz'
                (args.evidence/name).write_bytes(gzip.compress(output, mtime=0))
                run['responses'].append(dict(index=index, response_file=name,
                    sha256=hashlib.sha256(output).hexdigest(), wall_s=time.monotonic()-began,
                    verdict=verdict(result)))
                save()
        finally:
            stop(process)
            run['stopped'] = process.poll() is not None
            run['exit_code'] = process.poll()
            log.close()
            executor.shutdown()
            node.destroy_node()
            context.shutdown()
            save()
    differences = []
    for index, case in enumerate(cases):
        a = report['variants']['A']['responses'][index]['verdict']
        b = report['variants']['B']['responses'][index]['verdict']
        if a != b or a != case['original']:
            differences.append(dict(index=index, original=case['original'], A=a, B=b))
    report.update(differences=differences, fixed_witness_difference_count=len(differences),
                  capture_complete=True, replay_possible=True)
    save()
    print(json.dumps(dict(cases=len(cases), differences=len(differences))))


if __name__ == '__main__':
    main()
