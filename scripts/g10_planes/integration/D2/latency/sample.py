"""A persistent v4 Unix client and queue, isolated in one workspace per process."""
import inspect
import json
from pathlib import Path
import sys
import traceback
from time import monotonic_ns

import pytest

root = Path.cwd()
review = root / 'deployment_ws/scripts'
sys.path[:0] = list(map(str, [
    root / 'scripts/g7_placement_view/v4', root, root / 'scripts/g10_planes/f06c',
    root / 'src/luggage_planning/test', root / 'src/luggage_planning/scripts',
    review, review / 'orin_web_lite', review / 'packing_review',
]))

from fixture import O, SCAN, click, confirm, digest
from test_choices import Dashboard, LocalWeb, Sensor, StudySession, commands, completed, serve
from luggage_msgs.srv import PrepareStudyCandidate


class Probe(Sensor):
    def _recapture(self, request_id, confirmed, entered):
        self.times = dict(dequeue=entered)
        try:
            return super()._recapture(request_id, confirmed, entered)
        finally:
            self.times['recaptured'] = monotonic_ns()

    def _submit(self, wire):
        self.times['submitted'] = monotonic_ns()
        self.wire = wire
        return super()._submit(wire)


def measure(sensor, web, ref, target, request, outcome, sequence):
    sensor.failure = '' if outcome == 'VERIFIED' else 'NO_VALID_SOLUTION'
    body = dict(ref, placement_id=target, request_id=request)
    sensor.times = {}
    record = dict(input=body, outcome=outcome, sequence=sequence)
    try:
        start = monotonic_ns()
        ack = web.candidate('choose', **body)
        receipt = monotonic_ns()
        record.update(start=start, receipt=receipt, ack=ack)
        assert ack['state'] == 'QUEUED' and ack['sequence'] == sequence
        result = completed(web, ref, request)
        record.update(result=result, finished=monotonic_ns())
        assert all(ack[k] == result[k] == value for k, value in body.items())
        assert result['state'] == outcome
        assert result['diagnostic'] == (sensor.failure or 'STUDY_CANDIDATE_VERIFIED')
        assert len(result['path']) == (6 if outcome == 'VERIFIED' else 0)
        assert len(sensor.calls) == len(sensor.samples) == sequence + 1
        assert sensor.calls[-1] == sensor.samples[-1] == request
        wire = sensor.wire
        assert isinstance(wire, PrepareStudyCandidate.Request)
        assert all(getattr(wire, k) == value for k, value in body.items())
        record.update(domain=wire.domain.domain_sha256, frames=sensor.stream.track.sequence)
        assert record['frames'] == sequence
    finally:
        record.update(sensor.times)
        with (sensor.folder / 'trace.jsonl').open('a') as trace:
            print(json.dumps(record), file=trace)
    return record


def run(folder, batch):
    sources = [O/'layer.npz', O/'planes.json', SCAN/'scene.yaml', SCAN/'metadata.json']
    imports = {c.__name__: inspect.getfile(c) for c in (StudySession, PrepareStudyCandidate, Sensor, Dashboard)}
    (folder/'inputs.json').write_text(json.dumps(dict(
        imports=imports, sha256={str(p): digest(p) for p in sources}), indent=2))
    for name in ('StudySession', 'PrepareStudyCandidate'):
        if not Path(imports[name]).is_relative_to(root/'install'):
            raise RuntimeError(f"Wrong overlay for {name} at {imports[name]}")

    with pytest.MonkeyPatch.context() as patch:
        sensor = Probe(folder, patch)
        sensor.session.begin()
        with serve(str(folder), Dashboard(sensor, folder)):
            web = LocalWeb(str(folder))
            x = sensor._current.measured['3'].index(1)
            req = confirm(web.select(click(web.read(), x % 149, x // 149)))
            assert web.confirm(req).diagnostic == 'COMPLETED'
            ref, targets = commands(web, web.read())
            forged = dict(ref, catalog_id='f'*64, placement_id=targets[0], request_id='forged')
            with pytest.raises(ValueError, match='^STALE_CATALOG$') as error:
                web.candidate('choose', **forged)
            assert sensor.calls == sensor.samples == ['test-request']
            (folder/'control.json').write_text(json.dumps(dict(input=forged, rejection=str(error.value))))
            print('ready', flush=True)
            sequence = 0
            for line in sys.stdin:
                number, outcome = line.split()
                for index in range(batch):
                    sequence += 1
                    key = f'{outcome}-{number}-{index}'
                    row = measure(sensor, web, ref, targets[0], key, outcome, sequence)
                    print(json.dumps(row), flush=True)
            sensor.session.invalidate()


if __name__ == '__main__':
    try:
        run(Path(sys.argv[1]), int(sys.argv[2]))
    except (AssertionError, ValueError, pytest.fail.Exception):
        traceback.print_exc()
        sys.exit(3)
