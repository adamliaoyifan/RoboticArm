"""Linux process identity and read-only discovery for acceptance sessions."""
from dataclasses import dataclass
import os
from pathlib import Path
import re

MARKER = 'ROBOTICARM_ACCEPTANCE_SESSION'
BOOT = Path('/proc/sys/kernel/random/boot_id').read_text().strip()


@dataclass(frozen=True)
class Process:
    pid: int
    start: int
    group: int
    session: int


def identity(pid):
    try:
        raw = Path(f'/proc/{pid}/stat').read_text()
        fields = raw[raw.rindex(')')+2:].split()
        if fields[0] not in ('Z', 'X'):
            return Process(pid, int(fields[19]), int(fields[2]), int(fields[3]))
    except (OSError, ValueError, IndexError):
        pass
    return None


def owned(proc, token):
    if not re.fullmatch('[0-9a-f]{32}', token):
        return False
    path = Path(f'/proc/{proc.pid}')
    try:
        return (path.stat().st_uid == os.getuid()
                and f'{MARKER}={token}'.encode() in (path/'environ').read_bytes().split(b'\0')
                and identity(proc.pid) == proc)
    except OSError:
        return False


def processes():
    for path in Path('/proc').iterdir():
        if path.name.isdigit():
            proc = identity(int(path.name))
            if proc:
                yield proc


def members(token):
    return [p for p in processes() if owned(p, token)]


def send(proc, token, sig):
    # A pidfd pins the target even if it exits between validation and delivery.
    try:
        import signal
        fd = os.pidfd_open(proc.pid)
        try:
            if owned(proc, token):
                signal.pidfd_send_signal(fd, sig)
        finally:
            os.close(fd)
    except ProcessLookupError:
        pass


def detected():
    """Names are diagnostic hints only. Never authorize signals from this list."""
    known = {'livox_ros_driver2_node', 'realsense2_camera_node', 'observer_self_mask_node',
             'observer_node', 'cps_telemetry', 'cps_telemetry_node.py', 'scene_assets_node',
             'robot_state_publisher', 'container_tf_publisher', 'trajectory_executor'}
    for proc in processes():
        try:
            path = Path(f'/proc/{proc.pid}')
            args = (path/'cmdline').read_bytes().decode(errors='replace').split('\0')
        except OSError:
            continue
        name = Path(args[0]).name
        if name.startswith('python'):
            name = next((Path(a).name for a in args[1:] if a and not a.startswith('-')), '')
        if name in known:
            yield proc, name
        elif name == 'monitor.py' and any('/perception_web/monitor.py' in a for a in args):
            yield proc, 'perception_web'
        elif name == 'ros2' and 'launch' in args:
            for launch in ('scene_hardware.launch.py', 'orin_mapping.launch.py',
                           'orin_perception.launch.py', 'hardware_packing.launch.py'):
                if launch in args:
                    yield proc, launch


def bound_ports():
    """Report listeners without opening a connection or sending packets."""
    result = set()
    for protocol in ('udp', 'tcp'):
        for suffix in ('', '6'):
            path = Path('/proc/net/'+protocol+suffix)
            if not path.exists():
                continue
            for row in path.read_text().splitlines()[1:]:
                fields = row.split()
                if protocol == 'udp' or fields[3] == '0A':
                    result.add((protocol, int(fields[1].split(':')[1], 16)))
    return result
