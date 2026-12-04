"""Diagnostic full-route revalidation; never authorizes execution.

Replay the original request first, then replace only its carry trajectory.
Preserve all scenes, support rules, TCP checks and other legs. Both attempts
are retained, including deadline/refusal outcomes. No simulator is launched.
"""
import argparse
import copy
import gzip
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def main():
    import rclpy
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_msgs.srv import PrepareJointOperationV2, ValidateRouteV2
    from trajectory_msgs.msg import JointTrajectory
    from luggage_planning.joint_operation.certification import _wire_leg, _valid_response
    from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', type=Path, required=True)
    parser.add_argument('--candidate', type=Path, required=True)
    parser.add_argument('--validator', type=Path, required=True)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--domain', type=int, default=37)
    parser.add_argument('--budget', type=float, default=5.)
    args = parser.parse_args()
    if not 0 < args.budget <= 5.:
        raise ValueError('certification diagnostic cap is 5 seconds')
    args.evidence.mkdir(parents=True, exist_ok=False)
    report = dict(scope='offline_full_route_diagnostic', execution_authorized=False,
                  performance_gate='not_evaluated', attempts=[], domain=args.domain)
    process = node = executor = None
    context = rclpy.context.Context()
    try:
        boundaries = [json.loads(line) for line in
            (args.case/'prepare/boundaries.jsonl').read_text().splitlines()]
        def original(boundary, message_type):
            row = next(r for r in reversed(boundaries) if r['boundary'] == boundary)
            raw = gzip.decompress((args.case/'prepare'/row['file']).read_bytes())
            if hashlib.sha256(raw).hexdigest() != row['sha256']:
                raise ValueError('ORIGINAL_HASH_MISMATCH')
            return raw, deserialize_message(raw, message_type)
        request_raw, original_request = original('certification_request', ValidateRouteV2.Request)
        response_raw, original_response = original('certification_response', ValidateRouteV2.Response)
        plan = deserialize_message(gzip.decompress((args.case/'prepare_response.cdr.gz').read_bytes()),
                                   PrepareJointOperationV2.Response).plan
        if (hashlib.sha256(request_raw+response_raw).hexdigest() != plan.certificate_id
                or _valid_response(original_response, original_request, plan.model_sha256)):
            raise ValueError('ORIGINAL_CERTIFICATE_MISMATCH')
        carry_index = next(i for i, leg in enumerate(original_request.legs) if leg.edge_id == 'carry')
        candidate_raw = args.candidate.read_bytes()
        candidate = deserialize_message(candidate_raw, JointTrajectory)
        seed = original_request.legs[carry_index].knots
        if (candidate.joint_names != seed.joint_names
                or candidate.points[0].positions != seed.points[0].positions
                or candidate.points[-1].positions != seed.points[-1].positions):
            raise ValueError('CANDIDATE_ENDPOINT_MISMATCH')
        # This diagnostic requires every original knot in order. It does not
        # substitute a tolerance-based anchor match or relax aperture evidence.
        cursor = 0
        for anchor in seed.points:
            while cursor < len(candidate.points) and candidate.points[cursor].positions != anchor.positions:
                cursor += 1
            if cursor == len(candidate.points):
                raise ValueError('CANDIDATE_ANCHOR_MISSING_OR_OUT_OF_ORDER')
            cursor += 1
        report['source_hashes'] = {
            'original_request': hashlib.sha256(request_raw).hexdigest(),
            'original_response': hashlib.sha256(response_raw).hexdigest(),
            'candidate': hashlib.sha256(candidate_raw).hexdigest(),
            'validator': hashlib.sha256(args.validator.read_bytes()).hexdigest()}
        parameters = (args.case/'parameters.yaml').read_bytes()
        (args.evidence/'parameters.yaml').write_bytes(parameters)
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        rclpy.init(context=context, domain_id=args.domain)
        node = rclpy.create_node('postprocess_certification_probe', context=context)
        executor = rclpy.executors.SingleThreadedExecutor(context=context)
        executor.add_node(node)
        client = node.create_client(ValidateRouteV2, '/validate_route_v2')
        if client.wait_for_service(timeout_sec=1.):
            raise RuntimeError('DIAGNOSTIC_DOMAIN_OCCUPIED')
        environment = dict(os.environ, ROS_DOMAIN_ID=str(args.domain))
        with (args.evidence/'validator.log').open('w') as log:
            process = subprocess.Popen([str(args.validator.resolve()), '--ros-args', '--params-file',
                str((args.evidence/'parameters.yaml').resolve())], env=environment,
                stdout=log, stderr=subprocess.STDOUT)
        if not client.wait_for_service(timeout_sec=15.):
            raise RuntimeError('VALIDATOR_DISCOVERY_TIMEOUT')
        for label in ('original', 'candidate'):
            began = time.monotonic()
            request = copy.deepcopy(original_request)
            if label == 'candidate':
                knots = tuple(JointKnot(tuple(p.positions), tuple(p.velocities), tuple(p.accelerations),
                    tuple(p.effort), p.time_from_start.sec*10**9+p.time_from_start.nanosec)
                    for p in candidate.points)
                leg = OperationLeg('carry', 'carry', 'candidate', request.scene_revision, 0,
                                   tuple(candidate.joint_names), knots)
                samples = _wire_leg(leg)
                target = request.legs[carry_index]
                target.knots = samples.knots
                target.n_samples = samples.n_samples
                target.sample_times_ns = samples.sample_times_ns
                target.sample_positions_flat = samples.sample_positions_flat
                request.route_digest = hashlib.sha256(b''.join(serialize_message(x)
                    for x in request.legs)).hexdigest()
            request.request_id = 'postprocess_diagnostic_'+label
            remaining = args.budget-(time.monotonic()-began)
            attempt = dict(label=label, passed=False, conversion_s=time.monotonic()-began,
                           candidate_samples=request.legs[carry_index].n_samples)
            report['attempts'].append(attempt)
            if remaining <= 0:
                attempt['reason'] = 'CONVERSION_EXHAUSTED_BUDGET'
                continue
            request.budget_s = remaining
            raw = serialize_message(request)
            (args.evidence/(label+'_request.cdr.gz')).write_bytes(gzip.compress(raw, mtime=0))
            future = client.call_async(request)
            executor.spin_until_future_complete(future,
                timeout_sec=max(0., args.budget-(time.monotonic()-began)))
            attempt['elapsed_s'] = time.monotonic()-began
            if not future.done():
                client.remove_pending_request(future)
                attempt['reason'] = 'RPC_DEADLINE'
                # Do not overlap a possibly still-running native request.
                break
            response = future.result()
            response_bytes = serialize_message(response)
            (args.evidence/(label+'_response.cdr.gz')).write_bytes(gzip.compress(response_bytes, mtime=0))
            reason = _valid_response(response, request, plan.model_sha256)
            attempt.update(passed=not reason and attempt['elapsed_s'] < args.budget,
                           reason=reason or ('LATE_RESPONSE' if attempt['elapsed_s'] >= args.budget
                                            else 'NATIVE_FULL_ROUTE_VALID'),
                           native_detail=response.detail)
    except Exception as error:
        report['error'] = type(error).__name__+': '+str(error)
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if context.ok():
            rclpy.shutdown(context=context)
        if process is not None:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5.)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    try:
                        process.wait(timeout=5.)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
            report['validator_reaped'] = True
        (args.evidence/'manifest.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report))
    return 0 if len(report['attempts']) == 2 and all(x['passed'] for x in report['attempts']) else 1


if __name__ == '__main__':
    raise SystemExit(main())
