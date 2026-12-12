"""Run N2 geometry parity in the isolated wheel before Humble policy replay."""
from concurrent.futures import ProcessPoolExecutor
from time import perf_counter_ns

import numpy as np

from ..device import Rejection, probe
from .contract import digest, read_manifest
from .geometry import cpu, Device


def parallel_cpu(inputs, workers):
    chunks = [np.array_split(array, workers) for array in inputs]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        return np.concatenate(list(pool.map(cpu, *chunks)))


def differences(actual, expected, policies):
    if actual.shape != expected.shape or expected.dtype != np.int32:
        raise ValueError('N2_VERDICT_SHAPE')
    summary = {}
    for index, policy in enumerate(policies):
        failed = np.argwhere((actual != expected)[index::len(policies)])
        first = None
        if len(failed):
            local, slot = map(int, failed[0])
            world = local*len(policies) + index
            first = dict(group=world, candidate_id=f'c{slot}',
                         actual=int(actual[world, slot]), expected=int(expected[world, slot]))
        summary[policy] = dict(differences=len(failed), first_difference=first)
    return summary


def verify_policy(args, report):
    report['manifest_sha256'] = digest(args.manifest)
    spec = read_manifest(args.manifest)
    report.update(backend='numpy_processes+warp_cuda', stage='decode',
                  scope='nominal_volume_only', policy_replay='required_on_humble',
                  unsupported=spec['unsupported'], cpu_workers=spec['cpu_workers'])
    (args.out / 'input.json').write_bytes(args.manifest.read_bytes())
    start = perf_counter_ns()
    with np.load(args.manifest.parent / 'geometry.npz', allow_pickle=False) as data:
        if set(data.files) != {'states', 'active', 'bounds'}:
            raise ValueError('N2_UNEXPECTED_INPUT')
        inputs = tuple(data[k] for k in ('states', 'active', 'bounds'))
    count = spec['expected']['groups']
    slots = len(spec['candidate_x_y_bottom_cells_quarter_turns'])
    if (inputs[0].shape != (count, 50, 40, 40) or inputs[2].shape != (count, slots, 6)
            or not all(np.array_equal(a[::2], a[1::2]) for a in inputs)):
        raise ValueError('N2_OBSERVATION_PAIR_MISMATCH')
    report.update(decode_ns=perf_counter_ns()-start, stage='cpu', groups=count,
                  nominal_queries_per_backend=count*slots)
    # Finish all worker processes before touching the CUDA runtime.
    start = perf_counter_ns()
    host = parallel_cpu(inputs, spec['cpu_workers'])
    report.update(cpu_ns=perf_counter_ns()-start, stage='cuda')
    np.save(args.out / 'cpu.npy', host, allow_pickle=False)
    report['runtime'] = probe(spec['device'])
    start = perf_counter_ns()
    device = Device(*inputs, device=spec['device'])
    report.update(upload_ns=perf_counter_ns()-start, batches=[])
    batches = []
    for begin in range(0, count, spec['gpu_batch']):
        ids = np.arange(begin, min(begin+spec['gpu_batch'], count), dtype=np.int32)
        start = perf_counter_ns()
        batches.append(device.evaluate(ids))
        report['batches'].append(dict(start=begin, count=len(ids), sync_ns=perf_counter_ns()-start))
    gpu = np.concatenate(batches)
    np.save(args.out / 'gpu.npy', gpu, allow_pickle=False)
    report['sha256'] = {name: digest(args.out / name) for name in ('cpu.npy', 'gpu.npy')}
    repeated = np.arange(spec['hidden_input_reruns'], dtype=np.int32)
    stable = (np.array_equal(cpu(*(a[repeated] for a in inputs)), host[repeated])
              and np.array_equal(device.evaluate(repeated), gpu[repeated]))
    report.update(stage='compare', stable_reruns=len(repeated) if stable else 0,
                  h2d_bytes=sum(a.nbytes for a in inputs) + (count+len(repeated))*4,
                  d2h_bytes=gpu.nbytes + len(repeated)*slots*4)
    # Expected outcomes are unavailable to either computation.
    expected = np.load(args.manifest.parent / 'expected.npy', allow_pickle=False)
    report['policies'] = {name: differences(result, expected, spec['placement_policies'])
                          for name, result in (('cpu', host), ('gpu', gpu))}
    if not stable or not np.array_equal(host, expected) or not np.array_equal(gpu, expected):
        raise Rejection('nominal_volume_difference', 'inspect policies and first_difference')
    report['stage'] = 'complete'
