"""Isolated test server only. No launch or production service registration."""
import json
from multiprocessing import get_context
import os
from pathlib import Path
from threading import Event, Thread
from time import monotonic_ns

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.serialization import serialize_message

from fixture import Fixture, capture, click, confirm
from luggage_msgs.srv import ConfirmStudyFace, PrepareStudy, ReadStudyView, SelectStudyFace
from luggage_planning.deploy.study_session import StudySession


def append(name, **values):
    with Path(name).open('a') as file:
        print(json.dumps(dict(ns=monotonic_ns(), pid=os.getpid(), **values)), file=file)


def server(pipe, timed, trace):
    rclpy.init()
    node = rclpy.create_node('test_study_owner')
    executor = MultiThreadedExecutor(3)
    executor.add_node(node)
    f = Fixture()
    samples, counts = [], [0, 0]
    group = ReentrantCallbackGroup()
    client = node.create_client(PrepareStudy, '/g10/study/prepare', callback_group=group)

    events = []
    def event(stage, **values):
        if trace:
            events.append(dict(ns=monotonic_ns(), pid=os.getpid(), stage=stage, version=version[0],
                               captures=counts[0], prepares=counts[1], **values))

    def flush():
        with Path('transitions.jsonl').open('a') as stream:
            for row in events:
                print(json.dumps(row), file=stream)
        events.clear()

    def count(request, response):
        counts[1] += 1
        event('SOLVING', request=request.request_id, face=request.selected.face_id,
              mask=request.selected.mask_sha256, observation=request.suction.observation_id,
              initial=request.evidence.initial_stamp_ns, confirmation=request.confirmed_stamp_ns,
              acquired=request.detection.header.stamp.nanosec + request.detection.header.stamp.sec*10**9,
              robot=request.robot_state_stamp_ns)
        response.result.diagnostic = 'COUNTED'
        return response

    def dispatch(request):
        future = client.call_async(request)
        done = Event()
        future.add_done_callback(lambda _: done.set())

        def wait():
            if not done.wait(10):
                raise TimeoutError
            return future.result().result
        return wait

    def observe(request_id, confirmed, steady):
        samples[-1]['confirm_ns'] = monotonic_ns() - started[0]
        counts[0] += 1
        event('RECAPTURING', request=request_id)
        return capture(request_id, confirmed, steady)

    def read(request, response):
        response.view = owner.read()
        return response

    def select(request, response):
        start = monotonic_ns()
        response = owner.select(request)
        samples.append(dict(select_ns=monotonic_ns()-start, start=start, trace=trace))
        version[0] = response.view.version
        event(response.diagnostic, x=request.x, y=request.y, face=response.view.selected.face_id)
        return response

    def consume(request, response):
        started[0] = monotonic_ns()
        response = owner.confirm(request)
        event(owner.read().state, request=request.request_id, outcome=response.diagnostic)
        if timed:
            samples[-1]['full_ns'] = monotonic_ns()-samples[-1]['start']
        return response

    owner = StudySession(lambda: f.box, observe, dispatch, lambda: node.get_clock().now().nanoseconds,
                         timeout_ns=120*10**9)
    version, started = [0], [0]
    node.create_service(PrepareStudy, '/g10/study/prepare', count, callback_group=group)
    node.create_service(ReadStudyView, '/study_test/read', read)
    node.create_service(SelectStudyFace, '/study_test/select', select)
    node.create_service(ConfirmStudyFace, '/study_test/confirm', consume)
    thread = Thread(target=executor.spin)
    thread.start()
    try:
        assert client.wait_for_service(10)
        event('WAITING')
        pipe.send(f.xy)
        while True:
            command = pipe.recv()
            if command == 'stop':
                break
            if command == 'begin':
                if timed == 'overhead':
                    trace = len(samples) % 2 == 1
                view = owner.begin()
                version[0] = view.version
                event(view.state, revision=view.evidence.restored_revision)
            elif command == 'map':
                f.box.evidence.restored_revision += 1
                event('MAP_CHANGED', revision=f.box.evidence.restored_revision)
            flush()
            pipe.send((counts, samples))
    finally:
        flush()
        executor.shutdown()
        thread.join()
        node.destroy_node()
        rclpy.shutdown()


def call(node, client, request):
    assert client.wait_for_service(timeout_sec=10)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=15)
    assert future.done(), client.srv_name
    return future.result()


def run(timed=False, trace=True):
    from ros_probe import require_isolation
    require_isolation()
    old = None
    for generation in range(1 if timed else 2):
        context = get_context('spawn')
        pipe, child = context.Pipe()
        worker = context.Process(target=server, args=(child, timed, trace), daemon=True)
        worker.start()
        child.close()

        def control(command):
            pipe.send(command)
            assert pipe.poll(10)
            return pipe.recv()

        nodes = []
        try:
            assert pipe.poll(60)
            xy = pipe.recv()
            rclpy.init()
            nodes = [rclpy.create_node('page_' + page) for page in ('a', 'b')]
            a, b = nodes
            get = a.create_client(ReadStudyView, '/study_test/read')
            select = a.create_client(SelectStudyFace, '/study_test/select')
            first = a.create_client(ConfirmStudyFace, '/study_test/confirm')
            second = b.create_client(ConfirmStudyFace, '/study_test/confirm')

            for i in range(11 if timed else 1):
                control('begin')
                view = call(a, get, ReadStudyView.Request()).view
                if old is not None:
                    restarted = call(b, second, old)
                    score('restart', 'STALE_VIEW', restarted.diagnostic)
                intent = click(view, *xy)
                selected = call(a, select, intent)
                assert selected.view.selected.face_id == '3'
                request = confirm(selected, f'test-{generation}-{i}')
                if generation:
                    control('map')
                    answer = call(b, second, request)
                    score('map', 'EVIDENCE_CHANGED', answer.diagnostic)
                else:
                    answer = call(a, first, request)
                    assert answer.result.diagnostic == 'COUNTED'
                    if not timed:
                        score('first', 'COMPLETED', answer.diagnostic)
                        repeated = call(b, second, request)
                        score('replay', ('REPLAY', answer.result.diagnostic),
                              (repeated.diagnostic, repeated.result.diagnostic))
                        old = request
                        protocol = dict(selection_bytes=len(serialize_message(intent)),
                                        response_bytes=len(serialize_message(selected)),
                                        session='redacted', version=view.version, xy=xy,
                                        request=request.request_id, confirmation='redacted',
                                        result=answer.result.diagnostic)
                        Path('sample.json').write_text(json.dumps(protocol, indent=2))
            counts, samples = control('counts')
            with Path('calls.csv').open('a') as stream:
                print(worker.pid, *counts, sep=',', file=stream)
            expected = 11 if timed else 1-generation
            score('calls-'+str(generation), [expected]*2, counts)
            if timed:
                return samples[1:]
        finally:
            for node in nodes:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            if worker.is_alive():
                pipe.send('stop')
            worker.join(10)
            if worker.is_alive():
                worker.terminate()
                worker.join()
            assert worker.exitcode == 0


def score(case, expected, actual):
    append('cases.jsonl', case=case, expected=expected, actual=actual)
    assert actual == expected, (case, expected, actual)


if __name__ == '__main__':
    Path('calls.csv').write_text('pid,recapture,prepare\n')
    run()
