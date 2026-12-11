"""Bounded transport to the installed C++ process; no planning computation here."""
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import time
from .evidence import atomic_json
from .native_runtime import process_snapshot


class CoreClient:
    def __init__(self, prefix, folder, *, urdf=None, srdf=None, startup_timeout_s=20.):
        self.prefix, self.folder = Path(prefix), Path(folder)
        self.urdf, self.srdf = urdf, srdf
        self.process = None
        self.startup_timeout_s = startup_timeout_s

    def __enter__(self):
        self.folder.mkdir(parents=True, exist_ok=False)
        executable = self.prefix/'luggage_decision_core/lib/luggage_decision_core/decision_core_cli'
        args = [str(executable)]
        if self.urdf is not None:
            args += [str(self.urdf), str(self.srdf)]
        self.log = (self.folder/'core.stderr.log').open('w')
        self.pending = bytearray()
        try:
            self.process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            stderr=self.log, start_new_session=True, bufsize=0)
            self.ready = self._read(time.monotonic()+self.startup_timeout_s)
            if self.ready.get('ready') is not True:
                raise RuntimeError('CORE_NOT_READY')
            atomic_json(self.folder/'ready.json',dict(processes=[process_snapshot(os.getpid()),process_snapshot(self.process.pid)]))
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def _read(self, deadline):
        while b'\n' not in self.pending:
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                raise TimeoutError('CORE_DEADLINE')
            ready, _, _ = select.select([self.process.stdout], [], [], remaining)
            if not ready:
                raise TimeoutError('CORE_DEADLINE')
            block = os.read(self.process.stdout.fileno(), 65536)
            if not block:
                raise RuntimeError('CORE_EXITED:'+str(self.process.poll()))
            self.pending.extend(block)
            if len(self.pending) > 40*1024*1024:
                raise RuntimeError('CORE_RESPONSE_CAP')
        line, _, rest = self.pending.partition(b'\n')
        self.pending = bytearray(rest)
        return json.loads(line)

    def call(self, request, *, deadline=None):
        deadline = time.monotonic()+10. if deadline is None else deadline
        raw = (json.dumps(request, separators=(',', ':'), allow_nan=False)+'\n').encode()
        if len(raw) > 40*1024*1024:
            raise ValueError('CORE_REQUEST_CAP')
        # A single owner consumes each response before sending another request.
        fd = self.process.stdin.fileno()
        offset = 0
        try:
            while offset < len(raw):
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('CORE_DEADLINE')
                _, writable, _ = select.select([], [fd], [], remaining)
                if not writable:
                    raise TimeoutError('CORE_DEADLINE')
                offset += os.write(fd, raw[offset:offset+4096])
            return self._read(deadline)
        except BaseException:
            self.stop(hard=True)
            raise

    def stop(self, *, hard=False):
        if self.process is not None and self.process.poll() is None:
            # SIGTERM/SIGKILL do not run a child's atexit observer. Its owner
            # captures the live end boundary before signalling, including hangs.
            if not (self.folder/'end.json').exists():
                atomic_json(self.folder/'end.json',dict(hard_stop=hard,processes=[process_snapshot(os.getpid()),process_snapshot(self.process.pid)]))
            os.killpg(self.process.pid, signal.SIGKILL if hard else signal.SIGTERM)
            try:
                self.process.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()

    def __exit__(self, *args):
        self.stop()
        if self.process is not None:
            self.process.stdin.close()
            self.process.stdout.close()
        self.log.close()
        atomic_json(self.folder/'teardown.json',dict(pid=self.process.pid if self.process else None,
            exit_code=self.process.returncode if self.process else None,
            all_exited=self.process is None or self.process.poll() is not None,
            end_boundary_available=(self.folder/'end.json').exists()))
