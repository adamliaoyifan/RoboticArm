"""One native transport endpoint for a physical-attachment owner's lifetime.

The owner serializes calls. A broken pipe, timeout or process exit is terminal;
we never recreate the endpoint and replay an uncertain physical command.
"""
import json
import os
from pathlib import Path
import select
import subprocess
import time


class AttachmentWorker:
    def __init__(self, helper, evidence_dir):
        self.helper = str(helper)
        self.log_path = Path(evidence_dir)/'transport.stderr.log'
        self.process = None
        self.log = None
        self.closed = False

    def run(self, command, *, timeout):
        if self.closed:
            raise OSError('ATTACHMENT_WORKER_CLOSED')
        deadline = time.monotonic()+timeout
        if self.process is None:
            self.log = self.log_path.open('xb')
            try:
                self.process = subprocess.Popen([self.helper, '--serve'], stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE, stderr=self.log, bufsize=0,
                    env=dict(os.environ, IGN_VERBOSE='0'))
            except BaseException:
                self.close()
                raise
        offset = self.log_path.stat().st_size
        raw = bytearray()
        try:
            if self.process.poll() is not None:
                raise OSError('ATTACHMENT_WORKER_EXITED')
            self.process.stdin.write((json.dumps(command[1:])+'\n').encode())
            while True:
                remaining = deadline-time.monotonic()
                if remaining <= 0 or not select.select([self.process.stdout], [], [], remaining)[0]:
                    raise subprocess.TimeoutExpired(command, timeout, output=bytes(raw),
                        stderr=self.log_path.read_bytes()[offset:])
                chunk = os.read(self.process.stdout.fileno(), 1)
                if not chunk:
                    raise OSError('ATTACHMENT_WORKER_RESPONSE_EOF')
                raw.extend(chunk)
                if chunk == b'\n':
                    break
            verdict = json.loads(raw)
            if verdict.get('success') is not True:
                self.close()
            return subprocess.CompletedProcess(command, 0 if verdict.get('success') is True else 1,
                stdout=raw.decode(), stderr=self.log_path.read_bytes()[offset:].decode(errors='replace'))
        except BaseException:
            self.close()
            raise

    def close(self):
        self.closed = True
        if self.process is not None:
            if not self.process.stdin.closed:
                self.process.stdin.close()
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=2.)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=2.)
            self.process.stdout.close()
        if self.log is not None:
            self.log.close()
