"""Own one pinned certification process; observe its paths and always reap it."""
from __future__ import annotations
import os
from pathlib import Path
import signal
import subprocess
import time
import yaml
from .evidence import CapturedLog, atomic_json, sha256


FORBIDDEN = ('/home/adamliao/work/elfin_humble_ws/src',
             '/home/adamliao/work/elfin_humble_ws/install')
ENV_KEYS = ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH', 'PATH')


def call_until(node, client, request, *, timeout_s, alive=lambda: True, cancel_work=lambda: None):
    """One real service call; abandon its sequence and stop owned work on timeout."""
    import rclpy
    if not 0. < timeout_s <= 120.:
        raise ValueError('FINITE_POSITIVE_RPC_BUDGET_REQUIRED')
    start=time.monotonic();future=client.call_async(request)
    while not future.done() and time.monotonic()-start < timeout_s:
        rclpy.spin_once(node,timeout_sec=min(.01,max(0.,timeout_s-(time.monotonic()-start))))
        if not alive():
            client.remove_pending_request(future)
            raise RuntimeError('CERTIFICATE_PROCESS_EXITED')
    if not future.done() or time.monotonic()-start >= timeout_s:
        client.remove_pending_request(future)
        future.cancel()
        cancel_work()
        raise TimeoutError('CERTIFICATION_DEADLINE')
    if future.exception() is not None:
        raise future.exception()
    return future.result(),time.monotonic()-start


def process_snapshot(pid):
    import sys
    root = Path('/proc') / str(pid)
    environment = dict(x.split('=', 1) for x in root.joinpath('environ').read_bytes().decode().split('\0') if '=' in x)
    result = dict(pid=pid, maps=root.joinpath('maps').read_text().splitlines(),
                  environment={k: environment.get(k, '') for k in ENV_KEYS})
    if pid == os.getpid():
        result['environment'] = {k: os.environ.get(k, '') for k in ENV_KEYS}
        result['modules'] = {k: str(getattr(v, '__file__', '')) for k, v in list(sys.modules.items())}
    text = str(result)
    result['forbidden_paths'] = [p for p in FORBIDDEN if p in text]
    if result['forbidden_paths']:
        raise RuntimeError('FORBIDDEN_RUNTIME_PATH')
    return result


class NativeCertificateRuntime:
    def __init__(self, prefix, folder, urdf, srdf):
        self.prefix, self.folder = Path(prefix).resolve(), Path(folder)
        self.urdf, self.srdf = urdf, srdf
        self.process = None
        self.node = None

    def __enter__(self):
        import rclpy
        from luggage_msgs.srv import ValidateRouteV2
        self.folder.mkdir(parents=True, exist_ok=False)
        executable = self.prefix / 'luggage_planning/lib/luggage_planning/validate_route_node'
        self.executable_sha = sha256(executable.read_bytes())
        params = self.folder / 'parameters.yaml'
        params.write_text(yaml.safe_dump({'validate_route_v2': {'ros__parameters': {
            'robot_description': self.urdf, 'robot_description_semantic': self.srdf,
            'use_sim_time': False}}}))
        self.log = CapturedLog(self.folder / 'native.log')
        rclpy.init()
        self.node = rclpy.create_node('cpp_shadow_certificate_client')
        self.client = self.node.create_client(ValidateRouteV2, '/validate_route_v2')
        if self.client.service_is_ready():
            self.__exit__(None, None, None)
            raise RuntimeError('CERTIFICATE_SERVICE_ALREADY_OWNED')
        try:
            self.process = subprocess.Popen([str(executable), '--ros-args', '--params-file', str(params)],
                                             stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
            if not self.client.wait_for_service(timeout_sec=20.):
                raise RuntimeError('CERTIFICATE_SERVICE_NOT_READY')
            atomic_json(self.folder / 'ready.json', dict(executable_sha256=self.executable_sha,
                        processes=[process_snapshot(os.getpid()), process_snapshot(self.process.pid)]))
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def call(self, request, *, timeout_s):
        def cancel():
            if self.process.poll() is None:
                os.killpg(self.process.pid,signal.SIGKILL)
                self.process.wait(timeout=.1)
        return call_until(self.node,self.client,request,timeout_s=timeout_s,
                          alive=lambda:self.process.poll() is None,cancel_work=cancel)

    def __exit__(self, *args):
        import rclpy
        try:
            snapshots = [process_snapshot(os.getpid())]
            if self.process is not None and self.process.poll() is None:
                snapshots.append(process_snapshot(self.process.pid))
            atomic_json(self.folder / 'end.json', dict(processes=snapshots))
        finally:
            if self.process is not None and self.process.poll() is None:
                os.killpg(self.process.pid, signal.SIGINT)
                try:
                    self.process.wait(timeout=5.)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid, signal.SIGKILL)
                    self.process.wait()
            if self.node is not None:
                self.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            self.log.close()
        atomic_json(self.folder / 'teardown.json', dict(pid=self.process.pid if self.process else None,
                    exit_code=self.process.returncode if self.process else None,
                    all_exited=self.process is None or self.process.poll() is not None))
