from itertools import product
import json
import os
from pathlib import Path
from time import monotonic_ns

import pytest


LIFECYCLE = 'src/luggage_perception/test/test_detector_session.py::test_detector_lifecycle'
CASES = set(product(('continuous', 'request', 'event'), (False, True), (True, False)))
GENERATIONS = [1, 2, 3, 4, 6, 8]


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class SessionProbe:
    def __init__(self, directory):
        self.directory = directory
        self.records = []
        self.shutdown = []

    @pytest.fixture(autouse=True)
    def measure_session(self, request, monkeypatch):
        case = request.node.callspec.params
        name = '{mode}-{asynchronous}-{local}'.format(**case)
        inputs = {}
        receipts = []
        pickup_outputs = request.module.pickup_outputs
        patch = monkeypatch.setattr

        def timed_outputs(source, link):
            create = pickup_outputs(source, link)

            def writer(kind, topic, qos):
                output = create(kind, topic, qos)
                publish = output.publish

                def send_yolo(message):
                    inputs[stamp_ns(message)] = dict(generation=message.generation,
                                                     instance_id=message.instance_id)
                    publish(message)

                def send_cloud(message):
                    sample = inputs[stamp_ns(message)]
                    sample['points'] = message.width * message.height
                    sample['input_ns'] = monotonic_ns()
                    publish(message)

                if kind is request.module.YoloDetections:
                    patch(output, 'publish', send_yolo)
                elif kind is request.module.PointCloud2:
                    patch(output, 'publish', send_cloud)
                return output

            return writer

        def time_frame_capture(target, method, callback):
            def receive(frame):
                receipts.append((monotonic_ns(), frame))
                callback(frame)

            patch(target, method, receive if method == 'publish' else callback)

        patch(request.module, 'pickup_outputs', timed_outputs)
        patch(monkeypatch, 'setattr', time_frame_capture)
        yield

        summary = self.directory / name / 'summary.json'
        for received, frame in receipts:
            stamp = stamp_ns(frame)
            sample = inputs[stamp]
            assert (frame.generation, frame.instance_id) == (sample['generation'], sample['instance_id'])
            elapsed = received - sample['input_ns']
            assert elapsed > 0
            self.records.append(dict(
                **case, **sample, workload=f'{name}-{frame.generation}', stamp_ns=stamp,
                receipt_ns=received, elapsed_ns=elapsed, candidates=len(frame.box.suction_candidates),
                pca_valid=frame.pca_valid, pca_reason=frame.pca_reason,
                support_valid=frame.support_valid, support_reason=frame.support_reason))
        if summary.exists():
            elapsed = json.loads(summary.read_text())['shutdown_sec']
            self.shutdown.append(dict(**case, shutdown_sec=elapsed))
            assert [frame.generation for _, frame in receipts] == GENERATIONS
            assert elapsed < 2.


def main():
    directory = Path(os.environ['DETECTOR_SESSION_EVIDENCE'])
    directory.mkdir(parents=True, exist_ok=True)
    probe = SessionProbe(directory)
    status = pytest.main(['-q', f'--junitxml={directory}/session.xml', LIFECYCLE], plugins=[probe])
    (directory / 'timing.json').write_text(json.dumps(dict(
        records=probe.records, shutdown=probe.shutdown), indent=2) + '\n')
    if status:
        return status
    observed = {(row['mode'], row['asynchronous'], row['local']) for row in probe.shutdown}
    assert observed == CASES and len(probe.shutdown) == len(CASES)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
