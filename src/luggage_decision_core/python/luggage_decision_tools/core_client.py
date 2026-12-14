"""Bounded transport to the installed C++ process; no planning computation here."""
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import time
from .evidence import CapturedLog, atomic_json
from .native_runtime import process_snapshot


class CoreClient:
    def __init__(self, prefix, folder, *, urdf=None, srdf=None, startup_timeout_s=20., curobo=None,
                 snapshot_process=None):
        self._snapshot_process = snapshot_process
        self.prefix, self.folder = Path(prefix), Path(folder)
        self.urdf, self.srdf = urdf, srdf
        self.process = None
        self.curobo = curobo
        self.motion = self.motion_binding = self.motion_binding_sha256 = None
        self.startup_timeout_s = startup_timeout_s
        self.end_boundary_unavailable_reason = ''

    def snapshot_process(self, pid):
        capture = process_snapshot if self._snapshot_process is None else self._snapshot_process
        return capture(pid)

    def __enter__(self):
        self.folder.mkdir(parents=True, exist_ok=False)
        executable = self.prefix/'luggage_decision_core/lib/luggage_decision_core/decision_core_cli'
        args = [str(executable)]
        if self.urdf is not None:
            args += [str(self.urdf), str(self.srdf)]
        self.log = CapturedLog(self.folder/'core.stderr.log')
        self.pending = bytearray()
        try:
            env = os.environ.copy()
            env.pop('ELFIN_MOTION_FD', None)
            channel = None
            if self.curobo is not None:
                from .curobo_bridge import MotionBroker, binding_sha256
                self.motion = MotionBroker(self.curobo, self.folder, self.urdf, self.srdf)
                self.motion_binding = self.motion.binding
                self.motion_binding_sha256 = binding_sha256(self.motion_binding)
                channel = self.motion.connect()
                env['ELFIN_MOTION_FD'] = str(channel.fileno())
            try:
                self.process = subprocess.Popen(
                    args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log,
                    env=env, pass_fds=(channel.fileno(),) if channel else (),
                    start_new_session=True, bufsize=0)
            finally:
                if channel:
                    channel.close()
            self.ready = self._read(time.monotonic()+self.startup_timeout_s)
            if self.ready.get('ready') is not True:
                raise RuntimeError('CORE_NOT_READY')
            if self.motion:
                from .curobo_peer import NATIVE_SHA
                if self.ready.get('model_sha256') != NATIVE_SHA:
                    raise RuntimeError('CORE_NATIVE_MODEL_DRIFT')
            atomic_json(self.folder/'ready.json',dict(processes=[self.snapshot_process(os.getpid()),self.snapshot_process(self.process.pid)]))
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def _read(self, deadline, request=None):
        while b'\n' not in self.pending:
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                raise TimeoutError('CORE_DEADLINE')
            readers = [self.process.stdout]
            if self.motion and request is not None:
                readers.append(self.motion.channel)
            ready, _, _ = select.select(readers, [], [], remaining)
            if self.motion and self.motion.channel in ready:
                self.motion.serve(request, deadline)
                continue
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
            return self._read(deadline, request)
        except BaseException:
            self.stop(hard=True)
            raise

    def stop(self, *, hard=False):
        try:
            if self.motion:
                self.motion.close()
        finally:
            self._stop_core(hard)

    def _stop_core(self, hard):
        if self.process is None:
            return
        if self.process.poll() is not None:
            if not (self.folder/'end.json').exists() and not self.end_boundary_unavailable_reason:
                self.end_boundary_unavailable_reason = 'PROCESS_EXITED_BEFORE_END_CAPTURE'
            return
        try:
            # SIGTERM/SIGKILL do not run a child's atexit observer. Its owner
            # captures the live end boundary before signalling, including hangs.
            if not (self.folder/'end.json').exists():
                parent = self.snapshot_process(os.getpid())
                try:
                    child = self.snapshot_process(self.process.pid)
                except (FileNotFoundError,ProcessLookupError,PermissionError) as error:
                    # /proc can disappear or refuse environ while the child
                    # exits. Only waitpid confirmation permits an absent record.
                    try:
                        self.process.wait(timeout=.05)
                    except subprocess.TimeoutExpired:
                        raise error
                    self.end_boundary_unavailable_reason = (
                        'PROCESS_EXITED_DURING_END_CAPTURE:'+type(error).__name__+':'+str(error))
                else:
                    atomic_json(self.folder/'end.json',dict(hard_stop=hard,processes=[parent,child]))
        except BaseException as error:
            self.end_boundary_unavailable_reason = 'END_CAPTURE_FAILED:'+type(error).__name__+':'+str(error)
            raise
        finally:
            # A path audit error still propagates, after owned work is reaped.
            if self.process.poll() is None:
                try:
                    os.killpg(self.process.pid, signal.SIGKILL if hard else signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    self.process.wait(timeout=.5)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(self.process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    self.process.wait()

    def __exit__(self, *args):
        try:
            self.stop()
        finally:
            if self.process is not None:
                self.process.stdin.close()
                self.process.stdout.close()
            self.log.close()
            atomic_json(self.folder/'teardown.json',dict(pid=self.process.pid if self.process else None,
                exit_code=self.process.returncode if self.process else None,
                all_exited=self.process is None or self.process.poll() is not None,
                end_boundary_available=(self.folder/'end.json').exists(),
                end_boundary_unavailable_reason=self.end_boundary_unavailable_reason))
