"""Independent distance evidence for frozen six-leg requests. No execution transport."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import time

from luggage_msgs.srv import ValidateRouteV2
from rclpy.serialization import deserialize_message
from .evidence import atomic_json, sha256
from .inputs import read_matrix
from .runtime_identity import verify_runtime

ARCHIVE = Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261211/attempt03')
ARCHIVE_SHA = '06b830499c5caf3cd592ba13a12764e14b1049bcaa719b7e3d2c409d1a9bdac5'
SIZES = {'inputs03_seed0': (261, 4869), 'A2_seed0': (468, 8830), 'B2_seed0': (417, 7627)}


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def read(path):
    return json.loads(path.read_text())


def states(route, decision):
    legs = decision['last_route_diagnostics']
    require(len(legs) == len(route.legs) == 6, 'SIX_LEGS')
    for n, (leg, diagnostic) in enumerate(zip(route.legs, legs)):
        phase = leg.load_state_index
        require(phase == (0, 0, 1, 1, 1, 2)[n], 'PHASE_ORDER')
        require(leg.n_samples == diagnostic['sampled_states'] == len(leg.sample_times_ns), 'SAMPLE_COUNT')
        for i, q in enumerate(diagnostic['knots']):
            yield phase, leg.edge_id, 'geometry', i, list(q)
        q = leg.sample_positions_flat
        require(len(q) == 6 * leg.n_samples, 'SAMPLE_WIDTH')
        for i in range(leg.n_samples):
            yield phase, leg.edge_id, 'timed', i, list(q[6*i:6*i+6])


def reference(row, keys):
    pairs = [p for p in keys if p['distance']]
    names = [(p['a'], p['b']) for p in pairs]
    d = row['distances']
    require(len(d) == len(set(names)) == len(pairs) > 0, 'PAIR_COVERAGE')
    require(all(math.isfinite(x) and x < 1e300 for x in d), 'PAIR_NONFINITE')
    minimum = min(d)
    ties = [i for i, v in enumerate(d) if abs(v - minimum) <= 1e-9]
    nearest = (row['native_a'], row['native_b'])
    require(abs(minimum - row['native']) <= 1e-9 and row['ties'] == ties, 'MIN_OR_TIE_MISMATCH')
    require(any(tuple(sorted(x.rsplit('#', 1)[0] for x in names[i])) == nearest for i in ties), 'NEAREST_BODY')
    require((minimum >= .002) == (row['native'] >= .002), 'VERDICT_DRIFT')
    return minimum



REFERENCE_SHA = 'd06ade6cdb1fc6a843960aa0088effa0a0df3b641c4581f8dade485d96c44464'


def check_proofs(proof, names, exact):
    require(len(names) == len(set(names)) == len(exact) == proof['pairs'], 'BOUND_INVENTORY')
    require(set(names) == set(exact), 'BOUND_KEYS')
    require(len(proof['lower']) == len(proof['sources']) == len(proof['separation']) == len(names),
            'BOUND_WIDTH')
    for key, lower, source, separation in zip(names, proof['lower'], proof['sources'], proof['separation']):
        if separation is not None:
            require(0. < separation <= exact[key], 'SEPARATION_OVERESTIMATE:'+key)
        if lower is None:
            require(source in ('U', 'X'), 'MISSING_SOURCE')
        else:
            require(source in ('G', 'M') and 0. < lower <= exact[key], 'MOTION_OR_BOX_OVERESTIMATE:'+key)
    minimum = None if None in proof['lower'] else min(proof['lower'])
    require(proof['lower_m'] == minimum, 'AGGREGATION_DRIFT')
    require(proof['skip'] == (minimum is not None and minimum >= .002), 'THRESHOLD_DRIFT')
    require(not proof['skip'] or min(exact.values()) >= .002, 'UNSAFE_ACCEPT')


def validate_bounds(directory, name, sequence, request, points, detail):
    manifest = directory/'manifest.json'
    require(sha256(manifest.read_bytes()) == REFERENCE_SHA, 'T03_REFERENCE_IDENTITY')
    reference_unit, = [unit for unit in read(manifest)['units'] if unit['unit'] == name]
    oracle = directory/(name+'.jsonl')
    for path, field in [(points, 'poses'), (request, 'request'), (oracle, 'trace')]:
        require(sha256(path.read_bytes()) == reference_unit[field+'_sha256'], 'REFERENCE_'+field)
    keys = {}
    totals = {mode: dict(states=0, skip=0, setup_s=0., runtime_s=0., global_s_on_proven_states=0.)
              for mode in ('plain', 'split')}
    with detail.open() as sample, oracle.open() as control:
        for i, (line, original, pose) in enumerate(zip(sample, control, sequence, strict=True)):
            row, recorded = json.loads(line), json.loads(original)
            require(i == row['index'] == recorded['index'] and
                    pose[0] == row['phase'] == recorded['phase'], 'STATE_INDEX')
            require(abs(row['global']-recorded['native']) <= 1.e-9 and row['global'] >= .002,
                    'GLOBAL_REFERENCE_DRIFT')
            inventory = reference_unit['inventory'][str(pose[0])]
            exact_keys = [p['a']+' / '+p['b'] for p in inventory if p['distance']]
            exact = dict(zip(exact_keys, recorded['distances'], strict=True))
            for mode, tally in totals.items():
                proof = row[mode]
                if 'keys' in proof:
                    require((mode, pose[0]) not in keys and row['relative_error'] <= 1.e-10, 'PHASE_CHANGE')
                    keys[mode, pose[0]] = proof['keys']
                    tally['setup_s'] += proof['setup_s']
                check_proofs(proof, keys[mode, pose[0]], exact)
                tally['states'] += 1
                tally['runtime_s'] += proof['elapsed_s']
                if proof['skip']:
                    tally['skip'] += 1
                    tally['global_s_on_proven_states'] += row['global_s']
    require(len(keys) == 6, 'INCOMPLETE_PHASES')
    return dict(unit=name, checked=len(sequence), strategies=totals, reference_sha256=REFERENCE_SHA,
                poses_sha256=sha256(points.read_bytes()), request_sha256=sha256(request.read_bytes()),
                trace_sha256=sha256(detail.read_bytes()))


def run_unit(target, name, binary, bounds_reference=None):
    src = ARCHIVE/'matrix06'/name/'decision'
    request = src/'wire/request.cdr'
    raw = request.read_bytes()
    receipt = read(src/'box01/manifest.json')['result']
    require(sha256(raw+(src/'wire/response.cdr').read_bytes()) == receipt['certificate_id'], 'WIRE_BINDING')
    model = receipt['model_resources']
    for kind in ('urdf', 'srdf'):
        require(sha256(Path(model[kind]).read_bytes()) == model[kind+'_sha256'], 'MODEL_BINDING')
    route = deserialize_message(raw, ValidateRouteV2.Request)
    decision = read(src/'core_result.json')
    require(decision['certificate']['accepted'], 'NATIVE_CERTIFICATE')
    sequence = list(states(route, decision))
    counts = [sum(p[2] == kind for p in sequence) for kind in ('geometry', 'timed')]
    require(tuple(counts) == SIZES[name], 'MATRIX_SIZE')
    points = target/(name+'.poses')
    with points.open('x') as stream:
        for phase, _, _, _, q in sequence:
            require(len(q) == 6 and all(map(math.isfinite, q)), 'BAD_Q')
            print(phase, *q, file=stream)
    detail = target/(name+'.jsonl')
    command = [str(binary), model['urdf'], model['srdf'], str(request), str(points), str(detail)]
    start = time.monotonic()
    with (target/(name+'.log')).open('xb') as log:
        run = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    atomic_json(target/(name+'.exit.json'), dict(argv=command, code=run.returncode, wall_s=time.monotonic()-start))
    run.check_returncode()
    if bounds_reference is not None:
        return validate_bounds(bounds_reference, name, sequence, request, points, detail)
    inventory = {}
    stage = {}
    checked = 0
    with detail.open() as stream:
        for i, line in enumerate(stream):
            phase, leg, kind, ordinal, _ = sequence[i]
            row = json.loads(line)
            require(row['index'] == i and row['phase'] == phase, 'STATE_INDEX')
            if 'inventory' in row:
                require(phase not in inventory, 'REPEATED_PHASE')
                inventory[phase] = row['inventory']
            minimum = reference(row, inventory[phase])
            require(minimum >= .002, 'FROZEN_POSITIVE_REJECTED')
            metrics = stage.setdefault(leg+'/'+kind, dict(n=0, global_s=0., exact_s=0., minimum_m=math.inf))
            require(metrics['n'] == ordinal, 'SEGMENT_INDEX')
            metrics['n'] += 1
            metrics['global_s'] += row['global_s']
            metrics['exact_s'] += row['exact_s']
            metrics['minimum_m'] = min(metrics['minimum_m'], minimum)
            checked += 1
    require(checked == len(sequence) and len(inventory) == 3, 'PARTIAL_SEQUENCE')
    return dict(unit=name, checked=checked, counts=counts, stages=stage, inventory=inventory,
                poses_sha256=sha256(points.read_bytes()), trace_sha256=sha256(detail.read_bytes()),
                request_sha256=sha256(raw), certificate_id=receipt['certificate_id'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('matrix', 'baseline-prefix', 'candidate-prefix', 'evidence'):
        parser.add_argument('--'+arg, type=Path, required=True)
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--cpus', nargs=2, type=int, required=True)
    parser.add_argument('--phase', choices=['readiness'], required=True)
    parser.add_argument('--suite', choices=['T3'], required=True)
    parser.add_argument('--bounds-reference', type=Path, help='T03 frozen exact T3 directory')
    args = parser.parse_args()
    require(args.domain == 224 and args.cpus == [10, 11], 'EXECUTION_PROFILE')
    require(sorted(os.sched_getaffinity(0)) == args.cpus and os.environ.get('ROS_DOMAIN_ID') == '224', 'PROCESS_PROFILE')
    require(args.baseline_prefix.resolve() == Path('/tmp/elfin-planning-demand-v2/install-p0a-closed'), 'PREFIX')
    require(sha256((ARCHIVE/'manifest.json').read_bytes()) == ARCHIVE_SHA, 'ARCHIVE_IDENTITY')
    read_matrix(args.matrix)
    runtime = verify_runtime(args.baseline_prefix, args.candidate_prefix)
    args.evidence.mkdir(parents=True)
    executable = 'clearance_bounds_controls' if args.bounds_reference is not None else 'pair_reference'
    binary = args.candidate_prefix/'luggage_decision_core/lib/luggage_decision_core'/executable
    atomic_json(args.evidence/'runtime.json', runtime)
    rows = []
    for name in SIZES:
        row = run_unit(args.evidence, name, binary, args.bounds_reference)
        rows.append(row)
        print(name, row['checked'], flush=True)
    atomic_json(args.evidence/'manifest.json', dict(units=rows, binary_sha256=sha256(binary.read_bytes()),
                scoring=False, execution_authority=False, archive_sha256=ARCHIVE_SHA))


if __name__ == '__main__':
    main()
