"""A session owns exactly one subprocess and one in-flight decision."""
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import select
import shutil
import subprocess
import threading
import time

from .position_ranking import PositionRankingError


_MAX_BYTES = 1 << 20
_RANK_TIMEOUT_S = 0.25
_LOAD_TIMEOUT_S = 30.


def _wait(pipe, deadline, *, writing=False):
    remaining = deadline - time.monotonic()
    if remaining > 0:
        readable, writable, _ = select.select([] if writing else [pipe],
                                             [pipe] if writing else [], [], remaining)
        if readable or writable:
            return
    raise PositionRankingError('POLICY_TIMEOUT')


def _receive(pipe, deadline):
    data = bytearray()
    while not data.endswith(b'\n'):
        _wait(pipe, deadline)
        block = os.read(pipe.fileno(), 65536)
        if not block:
            raise PositionRankingError('POLICY_WORKER_EOF')
        data.extend(block)
        if len(data) > _MAX_BYTES:
            raise PositionRankingError('POLICY_OVERSIZE')
    reply = json.loads(data)
    if not isinstance(reply, dict) or reply.get('type') == 'error':
        raise PositionRankingError('POLICY_WORKER_ERROR: ' + str(reply)[:512])
    return reply


def _send(pipe, message, deadline):
    packet = memoryview(json.dumps(message, allow_nan=False, separators=(',', ':')).encode() + b'\n')
    if len(packet) > _MAX_BYTES:
        raise PositionRankingError('POLICY_OVERSIZE')
    while packet:
        _wait(pipe, deadline, writing=True)
        packet = packet[os.write(pipe.fileno(), packet[:4096]):]


def features(row):
    xyz, orientation, _ = row.key
    if len(xyz) != 3 or orientation not in ('wdh', 'dwh'):
        raise PositionRankingError('POLICY_POSITION_FORMAT')
    return [*xyz, int(orientation == 'dwh')]


def _check_scores(request, reply):
    if reply.get('type') != 'scores' or any(
            reply.get(key) != request[key] for key in ('request_id', 'window', 'ids')):
        raise PositionRankingError('POLICY_WRONG_RESPONSE')
    scores = reply.get('scores')
    if (not isinstance(scores, list) or len(scores) != len(request['ids'])
            or not all(type(x) in (int, float) and math.isfinite(x) for x in scores)):
        raise PositionRankingError('POLICY_INVALID_SCORES')
    return scores


def _worker_command():
    return (os.getenv('PACKING_ML_EXECUTABLE') or shutil.which('packing-ml')
            or str(Path.home() / '.local/share/elfin-envs/packing-pe-v1/bin/packing-ml'))


class RankerClient:
    def __init__(self, selection, geometry_hash, *, recorder=None):
        self.selection = selection
        self._lock = threading.Lock()
        self._serial = 0
        self._recorder = recorder
        self.last_decision = None
        started = time.monotonic()
        env = {k: v for k, v in os.environ.items() if k not in ('PYTHONPATH', 'PYTHONHOME')}
        try:
            self._worker = subprocess.Popen(
                [_worker_command(), 'serve', '--weights', selection.policy_weights,
                 '--geometry', geometry_hash], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                bufsize=0, env=env, start_new_session=True)
        except OSError as error:
            raise PositionRankingError('POLICY_WORKER_START_FAILED') from error
        try:
            ready = _receive(self._worker.stdout, started + _LOAD_TIMEOUT_S)
            self.receipt = ready.get('receipt')
            expected = dict(weights_sha256=selection.weights_sha256, geometry=geometry_hash,
                            manifest_sha256=selection.manifest_sha256,
                            normalization='identity-v1', features='position-v1', device='cpu',
                            inference='packing-ml/1')
            if (ready.get('type') != 'ready' or not isinstance(self.receipt, dict)
                    or self.receipt.get('architecture') not in ('linear-v1', 'candidate-mlp-v1')
                    or any(self.receipt.get(k) != v for k, v in expected.items())):
                raise PositionRankingError('POLICY_INVALID_RECEIPT')
        except BaseException:
            self.close()
            raise

    def close(self):
        if self._worker.poll() is None:
            self._worker.kill()
        self._worker.wait()
        self._worker.stdin.close()
        self._worker.stdout.close()

    def __call__(self, window):
        return self._rank(window, window.deadline_s)

    def rank_replay(self, window):
        return self._rank(window, time.monotonic() + _RANK_TIMEOUT_S)

    def _rank(self, window, expires):
        started = time.monotonic()
        deadline = min(expires, started + _RANK_TIMEOUT_S)
        if not self._lock.acquire(timeout=max(0., deadline - started)):
            raise PositionRankingError('POLICY_TIMEOUT_IN_QUEUE')
        decision = dict(request_id=window.request_id, batch_index=window.batch_index,
                        position_ranker=self.selection.position_ranker, receipt=self.receipt)
        try:
            digest = window.window_sha256
            decision['window_sha256'] = digest
            if window.observation.geometry_hash != self.receipt['geometry']:
                raise PositionRankingError('POLICY_WINDOW_GEOMETRY')
            if not window.positions or len(set(window.native_order)) != len(window.positions):
                raise PositionRankingError('POLICY_INVALID_WINDOW')
            rows = window.positions[:4] if self.selection.position_ranker == 'hybrid' else window.positions
            self._serial += 1
            request = dict(type='rank', request_id=str(self._serial), window=digest,
                           ids=[r.position_id for r in rows], features=[features(r) for r in rows],
                           valid=[True] * len(rows))
            if self._worker.poll() is not None:
                raise PositionRankingError('POLICY_WORKER_EXITED')
            _send(self._worker.stdin, request, deadline)
            scores = _check_scores(request, _receive(self._worker.stdout, deadline))
            by_id = dict(zip(request['ids'], scores))
            order = tuple(sorted(by_id, key=lambda x: (-by_id[x], x))) + window.native_order[len(rows):]
            if time.monotonic() >= deadline:
                raise PositionRankingError('POLICY_TIMEOUT')
            decision.update(scores=by_id, policy_order=order)
            return order
        except (PositionRankingError, OSError, ValueError, OverflowError, RecursionError) as error:
            decision['error'] = str(error)
            self.close()
            raise PositionRankingError(str(error)) from error
        finally:
            decision['elapsed_s'] = time.monotonic() - started
            self.last_decision = decision
            self._lock.release()
            if self._recorder is not None:
                self._recorder(decision)


@contextmanager
def open_ranker(selection, geometry_hash, *, recorder=None):
    if selection.position_ranker == 'native':
        yield None
        return
    client = RankerClient(selection, geometry_hash, recorder=recorder)
    try:
        yield client
    finally:
        client.close()
