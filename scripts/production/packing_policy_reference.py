#!/usr/bin/python3
"""Export the production N2 finite pool, or re-admit a detached geometry result."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
import gzip
import json
from pathlib import Path
import subprocess
import sys
from time import perf_counter_ns
import traceback

import numpy as np
from luggage_planning.joint_operation.admission_replay import canonical
from luggage_planning.joint_operation.search_configuration import SearchConfiguration

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from research.packing_newton.policy.contract import digest, read_manifest, specification
from research.packing_newton.policy.reference.decision import admit, rank
from research.packing_newton.policy.reference.fixtures import capture, candidates, schedule


def evaluate(job):
    spec, (name, dx, dy), replay, store = job
    began = perf_counter_ns()
    snapshot = capture(spec, name, dx, dy)
    slots = candidates(spec, dx, dy)
    captured = perf_counter_ns()
    gate, geometry, records, bounds, codes = admit(spec, snapshot, slots, replay, store)
    admitted = perf_counter_ns()
    results = []
    for policy in spec['placement_policies']:
        config = SearchConfiguration(mode=spec['operation_search_mode'], placement_policy=policy)
        row = rank(config, gate, geometry, slots, records, snapshot.volume)
        results.append(dict(row, fixture=name, offset_xy_cells=[dx, dy]))
    trace = dict(start_ns=began, capture_ns=captured-began, admission_ns=admitted-captured,
                 ranking_ns=perf_counter_ns()-admitted, source=snapshot.source.content_sha256)
    shape = snapshot.volume.dimensions_xyz[::-1]
    states = np.frombuffer(snapshot.volume.states, np.uint8).reshape(shape)
    active = np.asarray(snapshot.volume.active, np.uint8).reshape(shape)
    return results, trace, states, active, bounds, codes


def replay_codes(args, spec):
    live = json.loads((args.replay / 'result.json').read_bytes())
    if live['manifest_sha256'] != digest(args.manifest) or not live['passed']:
        raise ValueError('N2_REPLAY_IDENTITY_MISMATCH')
    paths = [args.replay / f'{backend}.npy' for backend in ('cpu', 'gpu')]
    for path in paths:
        if digest(path) != live['sha256'][path.name]:
            raise ValueError('N2_REPLAY_DIGEST_MISMATCH')
    cpu, gpu = (np.load(p, allow_pickle=False) for p in paths)
    if (cpu.shape != (spec['expected']['groups'], len(spec['candidate_x_y_bottom_cells_quarter_turns']))
            or cpu.dtype != np.int32 or gpu.dtype != np.int32
            or not np.array_equal(cpu, gpu) or not np.array_equal(cpu[::2], cpu[1::2])):
        raise ValueError('N2_REPLAY_GEOMETRY_MISMATCH')
    expected = np.load(args.manifest.parent / 'expected.npy', allow_pickle=False)
    if not np.array_equal(cpu, expected):
        raise ValueError('N2_PRODUCTION_GEOMETRY_MISMATCH')
    # Equality over every call allows one downstream replay of the shared gate.
    return gpu[::2]


def compare_rows(actual, expected):
    result = {}
    for row, reference in zip(actual, expected, strict=True):
        policy = row['policy']
        counts = result.setdefault(policy, dict(groups=0, accepted_groups=0, rejected_groups=0,
                                                differences=0, first_difference=None))
        counts['groups'] += 1
        counts['accepted_groups' if row['order'] else 'rejected_groups'] += 1
        # Same production owners and identical double inputs allow exact comparison.
        if canonical(row) != canonical(reference):
            counts['differences'] += 1
            if not counts['first_difference']:
                first = next((item['candidate_id'] for item, other in zip(
                    row['candidates'], reference['candidates'], strict=True)
                    if canonical(item) != canonical(other)), 'ranking_or_identity')
                counts['first_difference'] = dict(fixture=row['fixture'], offset=row['offset_xy_cells'],
                                                  candidate_id=first)
    return result


def run_schedule(args, pool, spec, *, tuning=False, codes=None):
    tasks = schedule(spec, tuning)
    jobs = []
    for i, case in enumerate(tasks):
        store = args.out / 'admission' / str(i) if not tuning and codes is None else None
        jobs.append((spec, case, None if codes is None else codes[i], store))
    rows, traces, inputs, expected = [], [], [], []
    dispatch = map if pool is None else pool.map
    for results, trace, states, active, bounds, verdicts in dispatch(evaluate, jobs):
        rows.extend(results)
        traces.append(trace)
        for _ in results:  # Both policies see precisely the same volume and nominal pool.
            inputs.append((states, active, bounds))
            expected.append(verdicts)
    prefix = 'tune_' if tuning else ''
    for name, payload in (('decisions', rows), ('times', traces)):
        # Wall time lives in the receipt. The decision digest binds only decisions.
        with gzip.GzipFile(args.out / f'{prefix}{name}.json.gz', 'wb', compresslevel=1, mtime=0) as stream:
            stream.write(canonical(payload))
    if codes is not None:
        # The detached calls must refer to the exact regenerated fixture, not
        # another observation that happened to give the same decisions.
        with np.load(args.manifest.parent / 'geometry.npz', allow_pickle=False) as original:
            for field, values in zip(('states', 'active', 'bounds'), zip(*inputs)):
                if not np.array_equal(original[field], np.stack(values)):
                    raise ValueError('N2_REPLAY_INPUT_MISMATCH:' + field)
    else:
        states, active, bounds = map(np.stack, zip(*inputs))
        np.savez_compressed(args.out / ('tune.npz' if tuning else 'geometry.npz'),
                            states=states, active=active, bounds=bounds)
        np.save(args.out / f'{prefix}expected.npy', np.stack(expected), allow_pickle=False)
    return rows


def hidden_controls(spec, rows, codes, out):
    """Mutate hidden fields before projecting the unchanged observation and slot pool."""
    controls = []
    cases = schedule(spec, tuning=False)
    for i, row in enumerate(rows[:spec['hidden_input_reruns']]):
        scene = dict(observation=cases[i//2], hidden_old=[],
                     future_incoming=[dict(dimensions=[.12, .10, .10])])
        original = dict(scene)
        scene.update(hidden_old=[dict(centre_container=[0., .01, spec['floor_z_container']+.05],
                                      dimensions=[.20, .10, .10])],
                     future_incoming=[dict(dimensions=[.25, .15, .20])])
        results, *_ = evaluate((spec, scene['observation'], None if codes is None else codes[i//2], None))
        unchanged = canonical(results[i % 2]) == canonical(row)
        controls.append(dict(original=original, mutated=scene, policy=row['policy'], unchanged=unchanged))
    (out / 'hidden_controls.json').write_bytes(canonical(controls))
    if not all(row['unchanged'] for row in controls):
        raise ValueError('HIDDEN_INPUT_INFLUENCE')
    return len(controls)


def run(args, report):
    if args.replay:
        spec = read_manifest(args.manifest)
        codes = replay_codes(args, spec)
    else:
        spec = specification()
        if spec != json.loads(args.manifest.read_bytes()):
            raise ValueError('N2_SPEC_MISMATCH')
        codes = None
    report.update(manifest_sha256=digest(args.manifest), unsupported=spec['unsupported'],
                  workers=args.workers, backend='production' if codes is None else 'production_with_volume_replay')
    executor = nullcontext() if args.workers == 1 else ProcessPoolExecutor(max_workers=args.workers)
    with executor as pool:
        if codes is None:
            report['tune_groups'] = len(run_schedule(args, pool, spec, tuning=True))
        rows = run_schedule(args, pool, spec, codes=codes)
    report.update(groups=len(rows), nominal_queries=sum(len(r['candidates']) for r in rows),
                  hidden_controls=hidden_controls(spec, rows, codes, args.out))
    report['production_calls'] = dict(shared_pools=len(rows)//2,
        bound_admission=sum(len(row['candidates']) for row in rows[::2]),
        nominal_gate_reached=sum(r['volume_checked'] for row in rows[::2] for r in row['candidates']),
        release_gate_reached=sum(r['release_centre_container'] is not None
                                 for row in rows[::2] for r in row['candidates']),
        scoring=sum(len(row['order']) for row in rows))
    if len(rows) != spec['expected']['groups']:
        raise ValueError('N2_INCOMPLETE_DOMAIN')
    if args.replay:
        reference = json.loads(gzip.decompress((args.manifest.parent / 'decisions.json.gz').read_bytes()))
        report['policies'] = compare_rows(rows, reference)
        if any(r['differences'] or not r['accepted_groups'] or not r['rejected_groups']
               for r in report['policies'].values()):
            raise ValueError('POLICY_DIFFERENCE')
    else:
        names = ('geometry.npz', 'expected.npy', 'decisions.json.gz', 'tune.npz', 'tune_expected.npy')
        (args.out / 'input.json').write_bytes(canonical(dict(
            spec=spec, sha256={name: digest(args.out / name) for name in names})))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--replay', type=Path, help='completed packing-newton verify N2 output')
    args = parser.parse_args()
    args.out.mkdir(parents=True)
    start = perf_counter_ns()
    root = Path(__file__).resolve().parents[2]
    def git(*parts):
        return subprocess.check_output(['git', *parts], cwd=root, text=True).strip()
    report = dict(command=sys.argv, revision=git('rev-parse', 'HEAD'),
                  dirty_count=len(git('status', '--porcelain', '-uall').splitlines()),
                  started_ns=start, passed=False)
    try:
        run(args, report)
        report['passed'] = True
    except Exception as exc:
        report.update(reason=str(exc), traceback=traceback.format_exc())
        raise
    finally:
        report['elapsed_s'] = (perf_counter_ns()-start)/1e9
        (args.out / 'result.json').write_bytes(canonical(report))
        print(json.dumps(report))


if __name__ == '__main__':
    main()
