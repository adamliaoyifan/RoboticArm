"""One private, ordered Newton control stream. No ROS or device drivers."""
import contextlib
from hashlib import sha256
import json
import os
from pathlib import Path
import sys


def _read_case(command, filename):
    path = Path(command['case'])
    if not path.is_absolute() or path.name != filename or path.stat().st_size > 256 * 1024**2:
        raise ValueError('INVALID_CONTROL_CASE')
    raw = path.read_bytes()
    if sha256(raw).hexdigest() != command['case_sha256']:
        raise ValueError('CONTROL_CASE_CHANGED')
    return path, json.loads(raw)


class ControlSession:
    def __init__(self, world, controller):
        self.world = world
        self.controller = controller
        self.sequence = 0
        self.stopped = False
        self.requests = set()
        self.pending_return = None

    def handle(self, command):
        """Consume a sealed P12 export exactly once, preserving the full P13 feedback."""
        if self.stopped:
            raise ValueError('SESSION_STOPPED')
        self.stopped = True
        if command['world'] != self.world or command['sequence'] != self.sequence + 1:
            raise ValueError('CONTROL_ROUTE_MISMATCH')
        if command['op'] == 'cancel':
            self.controller.cancel()
            return dict(world=self.world, ok=False, reason='CANCELLED')
        request = command['request_id']
        if command['op'] == 'execute':
            if not request or request in self.requests:
                raise ValueError('DUPLICATE_CONTROL_REQUEST')
            path, case = _read_case(command, 'arm.json')
            if (case['production_approved'] is not True or not case['certificate_id']
                    or case['identity']['request_id'] != request
                    or not case['plan_digest'] or case['plan_digest'] != command['plan_digest']):
                raise ValueError('UNCERTIFIED_OR_STALE_CONTROL_CASE')
            self.requests.add(request)
            output = path.with_name('control.json')
            with output.open('xb') as stream:
                result = self.controller.execute(case)
                digest = self._store(stream, result)
            self.pending_return = (case, digest, path.parent)
        elif command['op'] == 'return' and self.pending_return is not None:
            from .empty_return import execute_empty_return
            case, digest, directory = self.pending_return
            path, route = _read_case(command, 'return.json')
            if (path.parent != directory or route['control_sha256'] != digest
                    or route['world'] != self.world or request != case['identity']['request_id']
                    or request != route['request_id'] or route['model_sha256'] != case['identity']['model_sha256']
                    or route['plan_digest'] != command['plan_digest'] or route['plan_digest'] != case['plan_digest']
                    or not route['route_digest'] or not route['scene_digest']
                    or sha256((directory/'return_response.cdr').read_bytes()).hexdigest() != route['certificate_sha256']):
                raise ValueError('UNCERTIFIED_OR_STALE_RETURN')
            with path.with_name('return_control.json').open('xb') as stream:
                result = execute_empty_return(self.controller, case, route)
                digest = self._store(stream, result)
            self.pending_return = None
        else:
            raise ValueError('EXPLICIT_EXECUTE_REQUIRED')
        self.sequence += 1
        self.stopped = result['ok'] is not True or result['holding'] is not False or result['stopped']
        return dict(world=self.world, sequence=self.sequence, request_id=request, op=command['op'],
                    sha256=digest)

    @staticmethod
    def _store(stream, result):
        payload = json.dumps(result, allow_nan=False, separators=(',', ':')).encode()
        stream.write(payload)
        return sha256(payload).hexdigest()


def serve(world):
    """One bounded request per line. Closing stdin terminates the world."""
    # Preserve the reply pipe before moving both Python and native library logs to stderr.
    with os.fdopen(os.dup(sys.stdout.fileno()), 'w') as output, contextlib.redirect_stdout(sys.stderr):
        os.dup2(sys.stderr.fileno(), 1)
        from packing_newton.devices import SimulationController
        session = ControlSession(world, SimulationController(world))
        while raw := sys.stdin.buffer.readline(16385):
            try:
                if len(raw) > 16384 or not raw.endswith(b'\n'):
                    raise ValueError('INVALID_CONTROL_PACKET')
                reply = session.handle(json.loads(raw))
            except Exception as error:
                print(json.dumps(dict(error=type(error).__name__, reason=str(error))), file=output, flush=True)
                return 2
            print(json.dumps(reply), file=output, flush=True)
            if session.stopped:
                return 2
    return 0
