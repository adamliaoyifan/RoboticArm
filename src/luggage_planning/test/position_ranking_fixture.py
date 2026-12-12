"""PE-v1 D. Run on both revisions with the installed planning and test paths."""
import argparse
from dataclasses import dataclass, replace
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

from luggage_planning.joint_operation.position_batches import placement_position_key
from luggage_planning.joint_operation.preparation_search_policy import (
    BatchedPreparationSearch, CanonicalPreparationSearch,
)
from luggage_planning.joint_operation.search_configuration import SearchConfiguration
from luggage_planning.placement_prior.contracts import Transform


CONFIGURATIONS = tuple((mode, policy) for mode in ('batched', 'canonical')
                       for policy in ('legacy', 'priority'))
SIZES = (0, 1, 8, 16, 17)


@dataclass(frozen=True)
class Bound:
    candidate_id: str
    pose: Transform
    index: int


def bindings(count):
    for i in reversed(range(count)):
        xyz = (i / 32., 0., 1.1 if i % 4 == 3 else .65)
        for label, yaw in (('b', (0., 0., 1., 0.)), ('a', (0., 0., 0., 1.))):
            pose = Transform(xyz, yaw)
            bound = Bound(f'{i:02}-{label}', pose, i)
            target = SimpleNamespace(container_from_box=pose)
            yield bound, target
        yield replace(bound, candidate_id=f'{i:02}-alias'), target


def policy_for(mode, policy):
    cls = CanonicalPreparationSearch if mode == 'canonical' else BatchedPreparationSearch
    return cls(SearchConfiguration(mode=mode, placement_policy=policy))


def fixture(mode, policy, count, *, rows=None, visit_items=64, **kwargs):
    search = policy_for(mode, policy)
    state = SimpleNamespace(now=1., cancelled=False)
    clock, cancelled = lambda: state.now, lambda: state.cancelled
    trace = []
    schedule = search.make_schedule(began=1., planning_deadline=101.,
        clock=clock, cancelled=cancelled, trace=trace)
    schedule.configure(slots=32, native=64, branches=32, upper_present=count >= 4)

    def layer(row):
        return 'upper' if row[0].index % 4 == 3 else 'floor'

    def score(row):
        # Adjacent depth regions and equal quality use the native ID tie-break.
        i = row[0].index
        return (int(layer(row) == 'upper'), 0., i // 4, -(i // 2))

    source = search.candidate_source(bindings(count) if rows is None else rows,
        key=lambda row: placement_position_key(row[0].pose, 'D'), score=score,
        screen=lambda row: True, materialize=lambda row: row[0], layer=layer,
        clock=clock, deadline=101., cancelled=cancelled, trace=trace, schedule=schedule,
        batch_size=8, visit_items=visit_items, adjacent_regions=policy == 'legacy', **kwargs)
    return source, state


def drain(source):
    batches = []
    schedule = source.schedule
    while not source.done:
        selected = source.next_batch()
        ids = []
        for p in selected:
            ids.append([p.alternatives[i][0].candidate_id for i in p.alternative_order])
            for resource in schedule.used:
                if hasattr(schedule, 'layer_used'):
                    assert schedule.take(resource, layer=p.layer)
                else:
                    assert schedule.take(resource)
        batches.append(dict(dispatched=ids, pending=[p.order for p in source.pending.values()],
            raw=source.raw_count, done=source.done, remaining=schedule.record()['remaining'],
            by_layer={k: dict(v) for k, v in getattr(schedule, 'layer_used', {}).items()}))
        if len(batches) > 10:
            raise RuntimeError('D_CURSOR_DID_NOT_ADVANCE')
    return batches


def prepare(mode, policy, *, setup=None):
    from luggage_msgs.srv import PrepareJointOperationV2
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message
    from luggage_planning.joint_operation.search_keys import input_key
    from test_search_coverage import coverage_case
    from test_joint_search import Phases
    from test_joint_operation_planner import Connections, Certification
    from luggage_planning.joint_operation.batched_planner import BatchedSearchPlanner

    request, _, inputs, owner, _ = coverage_case(native_cap=8)
    # CDR padding varies across serializations of this fixture. Bind the decoded
    # scene fields, preserving the candidate ID and all actual planner inputs.
    scene = deserialize_message(inputs.snapshot.scene_cdr, PlanningScene)
    inputs = replace(inputs, snapshot=replace(inputs.snapshot,
        scene_content_hash=input_key('D-scene', scene)))
    phases = Phases(SimpleNamespace(now=10.))
    connections = Connections()
    connections.max_edge_s = 2.
    owner.planner = BatchedSearchPlanner(owner.planner.endpoints, connections, Certification(),
        phase_port=phases, velocity_scale=.2, acceleration_scale=.1, certification_reserve_s=2.,
        max_candidates=8, max_branch_attempts=8, max_branch_attempts_per_candidate=4, clock=lambda: 10.)
    owner.planner.placement_policy = policy
    owner.search_policy = policy_for(mode, policy)
    if setup is not None:
        setup(request, inputs, owner)
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
        deadline=40., revalidate=lambda *args: True)
    trace = json.loads(response.trace_json)
    return dict(success=response.success, reason=response.reason,
        candidate_id=response.plan.candidate_id, certificate_id=response.plan.certificate_id,
        phases=[(cid, phase) for cid, phase, _ in phases.calls],
        stop=[row[-1] for row in trace if row[0] == 'search_finished'])


def run_matrix(repeat):
    cases, timings = {}, {}
    for mode, policy in CONFIGURATIONS:
        key = mode + '-' + policy
        windows = {}
        elapsed = []
        for _ in range(repeat):
            total = 0
            for size in SIZES:
                source, _ = fixture(mode, policy, size)
                began = time.perf_counter_ns()
                actual = drain(source)
                total += time.perf_counter_ns() - began
                assert windows.setdefault(size, actual) == actual
                assert source.admitted_count == 2 * size
            elapsed.append(total)
        cases[key] = dict(identity=policy_for(mode, policy).configuration.identity,
                          windows=windows, preparation=prepare(mode, policy))
        timings[key] = elapsed
    return cases, timings


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--repeat', type=int, default=1)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    cases, timings = run_matrix(args.repeat)
    for name, result in [('cases', cases), ('wall_ns', timings)]:
        (args.out / (name + '.json')).write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(dict(module=sys.modules[placement_position_key.__module__].__file__,
                          configurations=len(cases), repeat=args.repeat, torch='torch' in sys.modules)))
