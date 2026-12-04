"""One bounded, read-only worker. It owns no execution or map permission."""
import threading
import time


class SuffixPrefetch:
    def __init__(self):
        self.worker = None
        self.stop = threading.Event()
        self.error = None

    def start(self, calculate, *, deadline, cancelled):
        if self.worker is not None:
            return False
        limit = min(deadline, time.monotonic()+5.)
        def run():
            try:
                calculate(limit, lambda: self.stop.is_set() or cancelled())
            except Exception as error:
                self.error = str(error)  # Diagnostic only; normal checks still run.
        self.worker = threading.Thread(target=run, name='suffix-prefetch', daemon=False)
        self.worker.start()
        return True

    def finish(self, *, cancel=False):
        if cancel:
            self.stop.set()
        if self.worker is not None:
            self.worker.join()  # Native call/wait uses the bounded five-second deadline.
        self.worker = None
        self.stop.clear()
