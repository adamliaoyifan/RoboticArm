"""One private, ordered Newton control stream. No ROS or device drivers."""
import contextlib
from hashlib import sha256
import json
from pathlib import Path
import sys


class ControlSession:
    def __init__(self, world, controller):
        self.world = world
        self.controller = controller
        self.sequence = 0
        self.stopped = False
        self.requests = set()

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
        if command['op'] != 'execute':
            raise ValueError('EXPLICIT_EXECUTE_REQUIRED')
        request = command['request_id']
        if not request or request in self.requests:
            raise ValueError('DUPLICATE_CONTROL_REQUEST')
        path = Path(command['case'])
        if not path.is_absolute() or path.name != 'arm.json' or path.stat().st_size > 256 * 1024**2:
            raise ValueError('INVALID_CONTROL_CASE')
        raw = path.read_bytes()
        if sha256(raw).hexdigest() != command['case_sha256']:
            raise ValueError('CONTROL_CASE_CHANGED')
        case = json.loads(raw)
        if (case['production_approved'] is not True or not case['certificate_id']
                or case['identity']['request_id'] != request
                or not case['plan_digest'] or case['plan_digest'] != command['plan_digest']):
            raise ValueError('UNCERTIFIED_OR_STALE_CONTROL_CASE')
        self.requests.add(request)
        self.sequence += 1
        # Never reset joints or payload state between boxes.
        with path.with_name('control.json').open('xb') as stream:
            result = self.controller.execute(case)
            payload = json.dumps(result, allow_nan=False, separators=(',', ':')).encode()
            stream.write(payload)
        self.stopped = result['ok'] is not True or result['holding'] is not False
        return dict(world=self.world, sequence=self.sequence, request_id=request,
                    sha256=sha256(payload).hexdigest())


def serve(world):
    """One bounded request per line. Closing stdin terminates the world."""
    output = sys.stdout
    with contextlib.redirect_stdout(sys.stderr):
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
