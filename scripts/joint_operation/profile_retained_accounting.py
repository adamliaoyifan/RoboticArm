#!/usr/bin/env python3
"""Profile a declared partial graph rebuilt from hash-checked captured payloads.

No ROS nodes or solver calls. Never interpret this as an original heap snapshot.
"""
import argparse
import cProfile
import gzip
import hashlib
import io
import json
from pathlib import Path
import pstats
import statistics
import time

from rclpy.serialization import deserialize_message
from luggage_msgs.srv import PrepareJointOperationV2, PlanSnapshotJointPathV2, RefineSnapshotToolTargetV2
from luggage_planning.joint_operation.connection import GeometricConnection
from luggage_planning.joint_operation.ik import SnapshotIKResult
from luggage_planning.joint_operation.memory_accounting import measure_roots, retained_size


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    folder = args.run/'runtime/prepare'
    journal = folder/'boundaries.jsonl'
    records = [json.loads(line) for line in journal.read_text().splitlines()]
    payloads, scenes, sources = {}, {}, []
    trace = None
    for record in records:
        kind = record.get('boundary')
        classes = {'prepare_response': PrepareJointOperationV2.Response,
                   'connection_response': PlanSnapshotJointPathV2.Response,
                   'connection_request': PlanSnapshotJointPathV2.Request,
                   'aperture_ik_response': RefineSnapshotToolTargetV2.Response}
        if kind not in classes:
            continue
        stored = (folder/record['file']).read_bytes()
        assert hashlib.sha256(stored).hexdigest() == record['stored_sha256']
        raw = gzip.decompress(stored)
        assert len(raw) == record['bytes'] and hashlib.sha256(raw).hexdigest() == record['sha256']
        message = deserialize_message(raw, classes[kind])
        sources.append(dict(file=record['file'], sha256=record['sha256']))
        if kind == 'prepare_response':
            trace = json.loads(message.trace_json)
        elif kind == 'connection_request':
            scenes.setdefault(message.scene_sha256, bytes(message.scene_cdr))
        elif kind == 'connection_response':
            payloads[message.request_id] = GeometricConnection(
                message.success, message.complete, message.reason,
                tuple(tuple(float(q) for q in point.positions) for point in message.geometric_path.points),
                message.checked_states)
        else:
            payloads[message.request_id] = SnapshotIKResult(message.complete, message.success,
                message.reason, tuple(float(q) for q in message.joints) if message.success else ())
    assert trace is not None
    results, attempts, prefix = {}, {}, []
    checkpoints = []
    def measure(label):
        roots = (('results', results), ('attempts', attempts), ('scenes', scenes), ('trace', prefix))
        trials = []
        for repeat in range(3):
            # Alternate order so cache warming is not always assigned to one variant.
            order = ('plain','logged') if repeat%2 == 0 else ('logged','plain')
            pair = {}
            for variant in order:
                began, cpu = time.perf_counter(), time.thread_time()
                if variant == 'plain':
                    size = retained_size(tuple(v for _,v in roots))
                else:
                    scan = measure_roots(roots)
                    size = scan['bytes']
                    pair['roots'] = scan['roots']
                    pair['objects'] = scan['objects']
                pair[variant] = dict(bytes=size, wall_s=time.perf_counter()-began,
                                     thread_cpu_s=time.thread_time()-cpu)
            assert pair['plain']['bytes'] == pair['logged']['bytes']
            trials.append(pair)
        checkpoints.append(dict(label=label, result_count=len(results), trace_rows=len(prefix), trials=trials))
        print(json.dumps({'checkpoint':label,'bytes':trials[-1]['logged']['bytes'],
                          'logged_median_s':statistics.median(t['logged']['wall_s'] for t in trials)}),flush=True)
        return roots
    total_results = sum(bool(event) and event[0] == 'work_result' for event in trace)
    for event in trace:
        prefix.append(event)
        if event and event[0] == 'work_result':
            # Only materialize known native connection/IK payloads. Missing phases
            # remain their real trace metadata, explicitly listed in the result.
            results[event[1]] = payloads.get(event[8], tuple(event))
            attempts[event[1]] = (event[8], event[4])
            if len(results) in (64,128,256,384,502,total_results):
                measure(str(len(results)))
    roots = measure('final')
    profiler = cProfile.Profile()
    profiler.runcall(measure_roots, roots)
    profiler.dump_stats(str(args.output/'scan.prof'))
    stream = io.StringIO()
    pstats.Stats(profiler,stream=stream).sort_stats('cumulative').print_stats(18)
    (args.output/'profile.txt').write_text(stream.getvalue())
    # Root removals measure ownership contributions without invoking any solver.
    ablations = {}
    for removed in ('results','trace','scenes'):
        ablations[removed] = measure_roots(tuple((k,v) for k,v in roots if k!=removed))
    trace_groups = {}
    for event in trace:
        trace_groups.setdefault(event[0], []).append(event)
    trace_sizes = {kind: dict(rows=len(rows), bytes=retained_size(rows))
                   for kind, rows in trace_groups.items()}
    import luggage_planning.joint_operation.memory_accounting as module
    report = dict(scope='Partial captured-data graph; not original process heap or full planning replay',
        missing='Context, candidates, cursors, full local-phase payloads, certificates and consumer maps omitted; scenes include all captured connection scenes at every checkpoint.',
        module_file=module.__file__, module_sha256=hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest(),
        journal_sha256=hashlib.sha256(journal.read_bytes()).hexdigest(), sources=sources,
        decoded_payloads=len(payloads), scenes=len(scenes), checkpoints=checkpoints,
        root_removal_controls=ablations, trace_groups=trace_sizes)
    (args.output/'result.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__ == '__main__':
    main()
