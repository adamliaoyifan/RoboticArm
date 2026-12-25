"""Handle cancellation at supervision checkpoints, after child ownership is recorded."""
import signal
import subprocess
import time


class RunSignals:
    def __init__(self):
        self.requested = None

    def __enter__(self):
        self.previous = {sig: signal.signal(sig, self._request)
                         for sig in (signal.SIGINT, signal.SIGTERM)}
        return self

    def __exit__(self, *args):
        for sig, handler in self.previous.items():
            signal.signal(sig, handler)

    def _request(self, signum, frame):
        if self.requested is None:
            self.requested = signal.Signals(signum)

    def check(self):
        if self.requested is not None:
            raise KeyboardInterrupt(self.requested.name)

    def pause(self, seconds):
        self.check()
        time.sleep(seconds)

    def wait(self, process, timeout):
        deadline = time.monotonic() + timeout
        while True:
            self.check()
            delay = min(.1, max(0., deadline - time.monotonic()))
            try:
                result = process.wait(timeout=delay)
            except subprocess.TimeoutExpired:
                if time.monotonic() >= deadline:
                    self.check()
                    raise
            else:
                self.check()
                return result
