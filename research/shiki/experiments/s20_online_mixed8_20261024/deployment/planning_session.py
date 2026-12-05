"""One preflight subprocess per s20-run session; no controller access.

Protocol replies use a separate FD so CUDA/native stdout cannot corrupt JSON.
The single-flight protocol prevents overlapping mutations of cached runtimes.
"""
import json
import os
from pathlib import Path
import selectors
import subprocess
import sys


class PlanningTicket:
    def __init__(self, session):
        self.session = session
        self.returncode = None

    def wait(self):
        if self.returncode is None:
            with selectors.DefaultSelector() as selector:
                selector.register(self.session.replies,selectors.EVENT_READ)
                if not selector.select(600.):
                    self.session.terminate()
                    raise RuntimeError('Persistent preflight timed out; see preflight/session logs')
            line = self.session.replies.readline()
            if not line:
                raise RuntimeError('Persistent preflight exited without a reply; see session.log')
            reply = json.loads(line)
            self.returncode = int(reply['returncode'])
            self.session.pending = None
        return self.returncode

    def poll(self):
        return self.returncode if self.returncode is not None else self.session.process.poll()

    def terminate(self):
        self.session.terminate()
        try:
            self.returncode=self.session.process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.session.process.kill()
            self.returncode=self.session.process.wait()
        self.session.pending=None


class PlanningSession:
    def __init__(self, env, log, cwd):
        read_fd,write_fd = os.pipe()
        try:
            self.process = subprocess.Popen(
                [sys.executable,str(Path(__file__).with_name('prepare_stack14_cycle.py')),
                 '--serve','--response-fd',str(write_fd)],
                env=env,cwd=cwd,stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT,
                text=True,bufsize=1,pass_fds=(write_fd,))
        except BaseException:
            os.close(read_fd)
            raise
        finally:
            os.close(write_fd)
        self.replies = os.fdopen(read_fd,'r')
        self.pending = None

    def submit(self, argv):
        if self.pending is not None:
            raise RuntimeError('A planning request is already outstanding')
        ticket = PlanningTicket(self)
        self.process.stdin.write(json.dumps(dict(argv=list(map(str,argv))))+'\n')
        self.process.stdin.flush()
        self.pending = ticket
        return ticket

    def terminate(self):
        if self.process.poll() is None:
            self.process.terminate()

    def close(self):
        if self.process.poll() is None:
            if self.pending is not None:
                self.terminate()
            else:
                try:
                    self.process.stdin.write(json.dumps(dict(stop=True))+'\n')
                    self.process.stdin.flush()
                except BrokenPipeError:
                    pass
        try:
            self.process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.process.kill();self.process.wait()
        self.process.stdin.close()
        self.replies.close()


def serve(response_fd):
    import contextlib
    import traceback
    from planning_runtime import RuntimePool
    from prepare_stack14_cycle import main
    pool = RuntimePool()
    with os.fdopen(response_fd,'w',buffering=1) as replies:
        for line in sys.stdin:
            message = json.loads(line)
            if message.get('stop'):
                break
            argv = message['argv']
            out = Path(argv[argv.index('--output')+1])
            out.mkdir(parents=True,exist_ok=True)
            code = 0
            with (out/'preflight.log').open('x') as log:
                with contextlib.redirect_stdout(log),contextlib.redirect_stderr(log):
                    try:
                        main(argv,runtime_pool=pool)
                    except Exception:
                        traceback.print_exc()
                        code = 1
            replies.write(json.dumps(dict(returncode=code,pid=os.getpid()))+'\n')
