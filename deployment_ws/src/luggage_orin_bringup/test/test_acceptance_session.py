"""Exercise foreground shutdown and orphan recovery without devices or DDS."""
import os
from pathlib import Path
import signal
import socket
import subprocess
import time

import pytest

SCRIPTS = Path(__file__).resolve().parents[3] / 'scripts'
CLI = SCRIPTS / 'acceptance.sh'
SESSION = SCRIPTS / 'acceptance_session.py'
WORKER = """
import os, signal, time
from pathlib import Path
def stop(*args):
    with open('signals', 'a') as log:
        print('INT', file=log)
signal.signal(signal.SIGINT, stop)
Path('ready').write_text(str(os.getpid()))
while not Path('signals').exists():
    time.sleep(.02)
time.sleep(.3)
"""
LAUNCH = """
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess
service = LaunchService(noninteractive=True)
service.include_launch_description(LaunchDescription([
    ExecuteProcess(cmd=['/usr/bin/python3', '-c', %r])
]))
raise SystemExit(service.run())
""" % WORKER


def wait_until(predicate):
    deadline = time.monotonic() + 7
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(.05)


@pytest.fixture
def isolated(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv('XDG_STATE_HOME', str(tmp_path))
    monkeypatch.setenv('ROS_DOMAIN_ID', '173')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'log'))
    managers = []

    def start(script, role='plan', *args):
        manager = subprocess.Popen(['/usr/bin/python3', '-B', SESSION, 'run', role,
                                    '/usr/bin/python3', '-c', script, *args],
                                   start_new_session=True)
        managers.append(manager)
        wait_until(lambda: Path('ready').exists() and Path('ready').stat().st_size)
        return manager

    yield start
    for manager in managers:
        if manager.poll() is None:
            manager.kill()
        manager.wait()
    subprocess.run([CLI, 'cleanup'], timeout=35)


def control(*args, domain='173'):
    return subprocess.check_output([CLI, *args], text=True, timeout=35,
                                   env=dict(os.environ, ROS_DOMAIN_ID=domain))


def test_nested_launch_single_interrupt(isolated):
    manager = isolated(LAUNCH)
    os.killpg(manager.pid, signal.SIGINT)
    time.sleep(.18)
    os.killpg(manager.pid, signal.SIGINT)
    assert manager.wait(timeout=10) == 0
    assert Path('signals').read_text().splitlines() == ['INT']
    assert '无登记' in control('status', 'plan')


def test_web_stop_scope_and_port_release(isolated):
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = str(probe.getsockname()[1])
    listener = """
import socket, sys
server = socket.socket()
server.bind(('127.0.0.1', int(sys.argv[-1])))
server.listen()
"""
    manager = isolated(listener + WORKER, 'web', '--port', port)
    assert 'web 运行中' in control('status', 'web')
    duplicate = subprocess.run(['/usr/bin/python3', '-B', SESSION, 'run', 'web',
                                '/bin/true', '--port', port], capture_output=True, text=True)
    assert duplicate.returncode and '端口占用' in duplicate.stderr
    control('stop', 'plan')
    control('stop', domain='172')
    control('cleanup')
    assert manager.poll() is None and not Path('signals').exists()
    assert '已停止' in control('stop', 'web')
    assert manager.wait(timeout=5) == 0
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', int(port)))
    assert '无登记' in control('stop')


def test_cleanup_orphan_in_new_session(isolated):
    manager = isolated("""
import subprocess, time
subprocess.Popen(['/usr/bin/python3', '-c', %r], start_new_session=True)
time.sleep(60)
""" % WORKER)
    manager.kill()
    manager.wait()
    assert 'plan 残留' in control('status', 'plan')
    with subprocess.Popen(['/bin/sleep', '60']) as unrelated:
        try:
            control('cleanup', 'plan')
            assert unrelated.poll() is None
        finally:
            unrelated.terminate()
    assert Path('signals').read_text().splitlines() == ['INT']
    assert '无登记' in control('status', 'plan')


def test_stubborn_worker_escalates(isolated, monkeypatch):
    # Shorten only the test supervisor's deadlines.
    monkeypatch.syspath_prepend(str(SCRIPTS))
    import acceptance_session as session
    import acceptance_processes as processes
    import secrets

    token = secrets.token_hex(16)
    monkeypatch.setattr(session, 'GRACE', .4)
    monkeypatch.setattr(session, 'TERM_WAIT', .4)
    worker = """
from pathlib import Path
import signal, time
def log(sig, frame):
    with open('signals', 'a') as output:
        print(signal.Signals(sig).name, file=output)
signal.signal(signal.SIGINT, log)
signal.signal(signal.SIGTERM, log)
Path('ready').touch()
time.sleep(60)
"""
    with subprocess.Popen(['/usr/bin/python3', '-c', worker], start_new_session=True,
                          env=dict(os.environ, **{processes.MARKER: token})) as child:
        try:
            wait_until(lambda: Path('ready').exists())
            assert session.drain(dict(token=token, role='plan'))
            assert child.wait(timeout=2) == -signal.SIGKILL
            assert Path('signals').read_text().splitlines() == ['SIGINT', 'SIGTERM']
        finally:
            child.kill()


def test_local_wrapper_registers_correct_role(isolated, tmp_path):
    import shutil
    scripts = tmp_path / 'deployment_ws/scripts'
    scripts.mkdir(parents=True)
    for name in ('acceptance.sh', 'orin_plan.sh', 'acceptance_session.py', 'acceptance_processes.py',
                 'acceptance_dds.bash'):
        shutil.copy(SCRIPTS / name, scripts)
    setup = tmp_path / 'scripts/setup'
    setup.mkdir(parents=True)
    (setup / 'env.sh').touch()
    (scripts / 'acceptance.py').write_text(WORKER)
    cli = scripts / 'acceptance.sh'
    manager = subprocess.Popen([cli, 'local', '--plan-only'], start_new_session=True)
    try:
        wait_until(lambda: Path('ready').exists())
        assert 'plan 运行中' in subprocess.check_output([cli, 'status', 'plan'], text=True)
        subprocess.run([cli, 'stop', 'plan'], check=True, timeout=10)
        assert manager.wait(timeout=5) == 0
        assert Path('signals').read_text().splitlines() == ['INT']
    finally:
        if manager.poll() is None:
            manager.kill()
            manager.wait()
        subprocess.run([cli, 'cleanup'], timeout=35)
