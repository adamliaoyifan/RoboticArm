"""PE-v1 D with collection enabled or disabled, also runnable on the P01 base."""
import argparse
import json
import os
from pathlib import Path
import time

from luggage_planning.joint_operation.admission_replay import digest
from luggage_planning.joint_operation.collection_diagnostics import CollectionDiagnostics
from luggage_planning.joint_operation.position_ranking import PositionObservation
from position_ranking_fixture import CONFIGURATIONS, SIZES, drain, fixture, policy_for, prepare

# The synthetic D positions use the model's deployment geometry label. No
# archived map or admission authority is asserted by this fixture.
GEOMETRY = '840466fe16b9036931302613f59a72d604e1f279cd13c15fdb1426b0b8673b74'


def observed_source(mode, policy, count, **kwargs):
    request = f'D-{mode}-{policy}-{count}'
    config = policy_for(mode, policy).configuration
    observation = PositionObservation(geometry_hash=GEOMETRY, snapshot_id=digest('D-map'),
        map_revision=7, observation_id='D-observation', observation_stamp_ns=12000000000,
        generation=1, box_wdh=(.25, .18, .12), search_mode=mode, placement_policy=policy,
        configuration_id=config.identity)
    source, _ = fixture(mode, policy, count, request_id=request, observation=lambda: observation,
                        **kwargs)
    return source


def collect(source, root, **kwargs):
    began = time.perf_counter_ns()
    sink = CollectionDiagnostics(source.request_id, root=root, **kwargs)
    source.collection_diagnostics = sink
    try:
        cases = drain(source)
    finally:
        sink.close()
        source.close()
    return cases, time.perf_counter_ns() - began


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--capture', action='store_true')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    cases, elapsed = {}, {}
    for mode, policy in CONFIGURATIONS:
        name = mode + '-' + policy
        elapsed[name] = []
        for count in SIZES:
            for iteration in range(args.repeat if count == 16 else 1):
                source = observed_source(mode, policy, count)
                folder = args.out / ('D' if iteration == 0 else f'repeat-{iteration}')
                result, ns = collect(source, str(folder) if args.capture else '')
                assert cases.setdefault(source.request_id, result) == result
                if count == 16:
                    elapsed[name].append(ns)
        if args.capture:
            os.environ['ELFIN_PLACEMENT_COLLECTION'] = str(args.out / ('prepare-' + name))
        else:
            os.environ.pop('ELFIN_PLACEMENT_COLLECTION', None)
        cases['prepare-' + name] = prepare(mode, policy)
    for filename, value in [('cases', cases), ('wall_ns', elapsed)]:
        (args.out / (filename + '.json')).write_text(json.dumps(value, indent=2) + '\n')
    print(json.dumps(dict(cases=len(cases), repeat=args.repeat, capture=args.capture)))


if __name__ == '__main__':
    main()
