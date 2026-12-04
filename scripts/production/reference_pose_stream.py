"""One bounded Pose_V stdout subscriber for the offline reference collector.

The subscriber is never restarted. Samples wait for a new complete original
message; previously cached bytes cannot satisfy a phase-transition request.
This module supplies no geometry or execution authority to product nodes.
"""
import os
import select
import subprocess
import threading
import time


class ReferencePoseStream:
    MESSAGE_LIMIT = 16 * 1024**2
    STDERR_LIMIT = 1024**2

    def __init__(self, command):
        self.command = list(command)
        self.process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        for stream in (self.process.stdout, self.process.stderr):
            os.set_blocking(stream.fileno(), False)
        self.condition = threading.Condition()
        self.stopping = threading.Event()
        self.error = ''
        self.buffer = b''
        self.latest = None
        self.sequence = self.received_bytes = 0
        self.stderr = bytearray()
        self.stderr_received_bytes = 0
        self.exit_code = None
        self.worker = threading.Thread(target=self._read, name='reference-pose-stream', daemon=True)
        self.worker.start()

    def _read(self):
        streams = [self.process.stdout, self.process.stderr]
        try:
            while streams and not self.stopping.is_set():
                ready, _, _ = select.select(streams, [], [], .1)
                for stream in ready:
                    chunk = os.read(stream.fileno(), 262144)
                    if not chunk:
                        streams.remove(stream)
                        continue
                    with self.condition:
                        if stream is self.process.stderr:
                            self.stderr_received_bytes += len(chunk)
                            if len(self.stderr)+len(chunk) > self.STDERR_LIMIT:
                                raise RuntimeError('REFERENCE_POSE_STDERR_LIMIT')
                            self.stderr.extend(chunk)
                            continue
                        self.received_bytes += len(chunk)
                        self.buffer += chunk
                        while b'\n\n' in self.buffer:
                            raw, self.buffer = self.buffer.split(b'\n\n', 1)
                            if not raw.strip():
                                continue
                            if len(raw) > self.MESSAGE_LIMIT:
                                raise RuntimeError('REFERENCE_POSE_MESSAGE_LIMIT')
                            self.sequence += 1
                            self.latest = (self.sequence, raw+b'\n\n', time.monotonic_ns())
                            self.condition.notify_all()
                        if len(self.buffer) > self.MESSAGE_LIMIT:
                            raise RuntimeError('REFERENCE_POSE_MESSAGE_LIMIT')
                code = self.process.poll()
                if code is not None and not ready:
                    break
            if not self.stopping.is_set():
                raise RuntimeError('REFERENCE_POSE_STREAM_EXIT')
        except Exception as error:
            with self.condition:
                self.error = type(error).__name__+':'+str(error)
                self.condition.notify_all()

    def sample(self, timeout_s):
        """Return one new complete frame or refuse, preserving original bytes."""
        with self.condition:
            previous = self.sequence
            ready = self.condition.wait_for(
                lambda: bool(self.error) or self.sequence > previous, timeout=timeout_s)
            if self.error:
                raise RuntimeError(self.error)
            if self.process.poll() is not None:
                raise RuntimeError('REFERENCE_POSE_STREAM_EXIT')
            if not ready:
                raise TimeoutError('REFERENCE_POSE_STREAM_TIMEOUT')
            return self.latest

    def stop(self):
        # Preserve an unexpected exit even if it races the owner's shutdown.
        if self.process.poll() is not None and not self.error:
            self.error = 'REFERENCE_POSE_STREAM_EXIT'
        self.stopping.set()
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                self.process.kill(); self.process.wait(timeout=3.)
                self.error = self.error or 'REFERENCE_POSE_STOP_FORCED'
        self.worker.join(timeout=3.)
        self.exit_code = self.process.returncode
        if self.worker.is_alive():
            self.error = self.error or 'REFERENCE_POSE_WORKER_STILL_RUNNING'
        for stream in (self.process.stdout, self.process.stderr):
            stream.close()
        return dict(command=self.command, pid=self.process.pid, exit_code=self.exit_code,
                    worker_joined=not self.worker.is_alive(), messages=self.sequence,
                    received_bytes=self.received_bytes, error=self.error,
                    stderr_received_bytes=self.stderr_received_bytes,
                    latest_received_monotonic_ns=self.latest[2] if self.latest else None,
                    retained_message_limit=self.MESSAGE_LIMIT, stderr_limit=self.STDERR_LIMIT)
