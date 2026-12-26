"""Optional offline verification with a second isolated ValidateRouteV2 process."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import replace
from hashlib import sha256
import json
import os
import signal
import subprocess
from threading import Lock
from types import SimpleNamespace

import numpy as np
import yaml
from luggage_planning.joint_operation.certification import _wire_leg
from luggage_planning.joint_operation.single_path_certification import NativeSinglePathCertificationPort

from .held_route import NativeChecks, never_cancelled


def split_carry(leg):
    """Only an original stationary knot can separate two unchanged polynomials."""
    if leg.name != 'carry' or len(leg.knots) != 3:
        return None
    pivot = leg.knots[1]
    if pivot.velocities != (0.,)*6 or pivot.accelerations != (0.,)*6:
        return None
    offset = pivot.time_from_start_ns
    prefix = replace(leg, knots=leg.knots[:2])
    suffix = replace(leg, knots=tuple(replace(k, time_from_start_ns=k.time_from_start_ns-offset)
                                     for k in leg.knots[1:]))
    full, a, b = map(_wire_leg, (leg, prefix, suffix))
    times = np.r_[a.sample_times_ns, np.array(b.sample_times_ns[1:])+offset]
    positions = np.r_[a.sample_positions_flat, b.sample_positions_flat[6:]]
    if (a.sample_positions_flat[-6:] != b.sample_positions_flat[:6]
            or not np.array_equal(full.sample_positions_flat, positions)
            or not np.allclose(full.sample_times_ns, times, rtol=0, atol=1e-5)):
        raise ValueError('PARTITION_CHANGED_CONTROLLER_SAMPLES')
    return prefix, suffix


class RestChecks(NativeChecks):
    def __init__(self, stack, extra, pool):
        super().__init__(stack)
        self.extra = extra
        self.pool = pool

    def certify_bundle(self, scenes, legs, digest, deadline):
        parts = split_carry(legs[0])
        if parts is None:
            return super().certify_bundle(scenes, legs, digest, deadline)
        prefix, suffix = parts
        future = self.pool.submit(self.extra.certify, scenes[0], suffix, digest,
                                  deadline=deadline, cancelled=never_cancelled)
        proofs = super().certify_bundle(scenes, (prefix, *legs[1:]), digest, deadline)
        return proofs[0], future.result(), *proofs[1:]


@contextmanager
def isolated_checks(stack):
    name = 'held_rest_check'
    service = '/held_rest_check/check'
    folder = stack.directory/'rest'
    folder.mkdir()
    params = folder/'parameters.yaml'
    config = yaml.safe_load((stack.directory/'parameters.yaml').read_text())
    params.write_text(yaml.safe_dump({name: config['validate_route_v2']}))
    records, lock = [], Lock()

    def record(kind, raw):
        with lock:
            filename = f'{len(records):04}_{kind}.cdr'
            (folder/filename).write_bytes(raw)
            records.append(dict(kind=kind, file=filename, sha256=sha256(raw).hexdigest()))

    def create_client(message_type, endpoint):
        if endpoint != '/validate_route_v2':
            raise ValueError('UNEXPECTED_NATIVE_ENDPOINT')
        return stack.node.create_client(message_type, service)

    executable = os.environ['JOINT_NATIVE_CERTIFIER_EXECUTABLE']
    with (folder/'service.log').open('wb') as log, ThreadPoolExecutor(max_workers=1) as pool:
        process = subprocess.Popen([executable, '--ros-args', '--params-file', str(params),
            '-r', '__node:='+name, '-r', '/validate_route_v2:='+service], stdout=log, stderr=subprocess.STDOUT)
        try:
            checks = RestChecks(stack, None, pool)
            main = checks.validator
            extra = NativeSinglePathCertificationPort(SimpleNamespace(create_client=create_client), stack.model,
                velocity_limits=main.velocity_limits, acceleration_limits=main.acceleration_limits,
                max_samples=main.max_samples, recorder=record)
            if not extra.client.wait_for_service(timeout_sec=5.):
                raise RuntimeError('MISSING_PARALLEL_VERIFIER')
            checks.extra = extra
            yield checks
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            (folder/'manifest.json').write_text(json.dumps(dict(records=records, exit=process.returncode)))
            if process.returncode != 0:
                raise RuntimeError('UNCLEAN_VERIFIER_SHUTDOWN')
