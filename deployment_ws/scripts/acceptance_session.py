"""Keep a foreground supervisor between the terminal and each acceptance graph."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

from acceptance_processes import BOOT, MARKER, bound_ports, detected, identity, members, send

ROOT = Path(__file__).resolve().parents[2]
DOMAIN = os.getenv('ROS_DOMAIN_ID') or '7'
ROLES = ('record', 'web', 'plan', 'local', 'orin', 'sensors')
STATE = Path(os.getenv('XDG_STATE_HOME') or Path.home()/'.local/state') / 'roboticarm' / (
    hashlib.sha256(f'{os.getuid()}:{ROOT}:{DOMAIN}'.encode()).hexdigest()[:20])
# Give the outer launch its own 15 s nested shutdown allowance before escalation.
GRACE = 22
TERM_WAIT = 4
KILL_WAIT = 2


def report_ports(ports):
    busy = sorted(set(map(tuple, ports)) & bound_ports())
    if busy:
        print('本机仍有端口占用，未按端口终止进程', busy, file=sys.stderr)
    return busy


def enabled(command, key):
    values = [arg.split(':=', 1)[1] for arg in command if arg.startswith(key + ':=')]
    return not values or values[-1].lower() not in ('false', '0')


def expected_ports(role, command):
    if role == 'web':
        parser = argparse.ArgumentParser(add_help=False)
        parser.add_argument('--port', type=int, default=8787)
        return [('tcp', parser.parse_known_args(command)[0].port)]
    if role in ('local', 'orin', 'sensors') and enabled(command, 'start_livox'):
        return [('udp', port) for port in (56301, 56401)]
    return []


def preflight(role, command):
    ports = expected_ports(role, command)
    if role in ('local', 'orin', 'sensors'):
        required = {'livox_ros_driver2_node': 'start_livox',
                    'realsense2_camera_node': 'start_d555'}
        drivers = [(p.pid, name) for p, name in detected()
                   if name in required and enabled(command, required[name])]
        if drivers:
            raise SystemExit(f'已有传感器驱动 {drivers}，请先检查 acceptance.sh status')
    if report_ports(ports):
        raise SystemExit('请检查已有服务或选择其他端口')
    return ports


def publish_record(path, record):
    # Lock before publishing. A crash during the PID update leaves the original
    # token readable so cleanup can still identify the whole session.
    pending = path.with_suffix('.pending')
    file = pending.open('w')
    try:
        fcntl.flock(file, fcntl.LOCK_EX)
        json.dump(record, file)
        file.flush()
        pending.replace(path)
        return file
    except BaseException:
        file.close()
        pending.unlink(missing_ok=True)
        raise


def deliver(record, targets, sig):
    print(record['role'], sig.name, [p.pid for p in targets], flush=True)
    for proc in targets:
        send(proc, record['token'], sig)


def drain(record, already_sent=False):
    """Let launch propagate INT before escalating against tagged survivors."""
    token = record['token']
    targets = members(token)
    if not targets:
        return True
    roots = [p for p in targets if p.pid == record.get('root')
             and p.start == record.get('start')]
    if not already_sent:
        deliver(record, roots or targets, signal.SIGINT)
        deadline = time.monotonic() + GRACE
        while targets and time.monotonic() < deadline:
            time.sleep(.2)
            targets = members(token)
            # A dead launcher cannot forward INT to a detached worker.
            if roots and roots[0] not in targets:
                detached = [p for p in targets if p.session != roots[0].session]
                if detached:
                    deliver(record, detached, signal.SIGINT)
                roots = []
    for sig, seconds in ((signal.SIGTERM, TERM_WAIT), (signal.SIGKILL, KILL_WAIT)):
        if not targets:
            return True
        deliver(record, targets, sig)
        deadline = time.monotonic() + seconds
        while targets and time.monotonic() < deadline:
            time.sleep(.2)
            targets = members(token)
    return not targets


def retire(path, record, already_sent=False):
    if record['boot'] == BOOT and not drain(record, already_sent):
        print('仍有残留，保留登记供 cleanup 重试', path, file=sys.stderr)
        return False
    path.unlink(missing_ok=True)
    path.with_suffix('.stop').unlink(missing_ok=True)
    print(record['role'], '已退出', flush=True)
    return not report_ports(record['ports'])


def supervise(role, command):
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, request_stop)
    token = secrets.token_hex(16)
    path = STATE / (token+'.json')
    with (STATE/'start.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        ports = preflight(role, command)
        # Reserve hardware ownership even while ROS discovery is still starting.
        for other in STATE.glob('*.json'):
            try:
                data = json.loads(other.read_text())
            except FileNotFoundError:
                continue
            except (ValueError, OSError) as exc:
                raise SystemExit(f'登记不可读 {other}: {exc}')
            if data['boot'] == BOOT and any(list(p) in data['ports'] for p in ports):
                raise SystemExit('已有同类登记，请检查 acceptance.sh status 或 cleanup')
        if stopping:
            return 130
        record = dict(role=role, token=token, boot=BOOT, started=time.time(),
                      manager=os.getpid(), ports=ports)
        file = publish_record(path, record)
        try:
            child = subprocess.Popen(command, start_new_session=True,
                env=dict(os.environ, **{MARKER:token, 'ROS_DOMAIN_ID':DOMAIN}))
        except BaseException:
            path.unlink()
            raise
        root = identity(child.pid)
        record.update(root=child.pid, start=root.start if root else None)
        previous = file
        file = publish_record(path, record)
        previous.close()
    print(f'管理 {role} PID/PGID={child.pid} 域={DOMAIN}', flush=True)
    try:
        sent_interrupt = False
        while child.poll() is None:
            if stopping or path.with_suffix('.stop').exists():
                # Popen owns the unreaped direct child; only its launch root receives INT.
                child.send_signal(signal.SIGINT)
                sent_interrupt = True
                try:
                    child.wait(timeout=GRACE)
                except subprocess.TimeoutExpired:
                    break
                break
            time.sleep(.15)
        ok = retire(path, record, already_sent=sent_interrupt)
        child.poll()
        if not ok or child.returncode is None:
            return 1
        return 0 if sent_interrupt and child.returncode in (0, -2, 130) else child.returncode
    finally:
        file.close()


def control(action, role):
    print(f'{ROOT}  ROS_DOMAIN_ID={DOMAIN}', flush=True)
    tracked = set()
    failed = False
    records = []
    # Read a consistent snapshot while a launcher registers its child PID.
    with (STATE/'start.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_SH)
        for path in STATE.glob('*.json'):
            try:
                data = json.loads(path.read_text())
            except FileNotFoundError:
                continue
            except (ValueError, OSError) as exc:
                print('登记不可读，未操作', path, exc, file=sys.stderr)
                failed = True
                continue
            if (not isinstance(data, dict) or data.get('token') != path.stem
                    or data.get('role') not in ROLES
                    or not {'ports', 'boot', 'started'} <= data.keys()):
                print('登记不匹配，未操作', path, file=sys.stderr)
                failed = True
                continue
            records.append((path, data))
    records = [(path, data) for path, data in records if not role or data['role'] == role]
    for path, record in sorted(records, key=lambda item: ROLES.index(item[1]['role'])):
        label = record['role']
        try:
            file = path.open()
        except FileNotFoundError:
            continue
        with file:
            try:
                fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
                active = False
            except BlockingIOError:
                active = True
            procs = members(record['token']) if record['boot'] == BOOT else []
            tracked.update(p.pid for p in procs)
            state = '运行中' if active else ('残留' if procs else '已退出')
            print(label, state, 'PID/PGID', record.get('root'), '成员', sorted(p.pid for p in procs),
                  '启动', time.strftime('%F %T',time.localtime(record['started'])), flush=True)
            if action == 'status':
                continue
            if not active:
                failed |= not retire(path, record)
            elif action == 'stop':
                path.with_suffix('.stop').touch()
                deadline = time.monotonic() + GRACE + TERM_WAIT + KILL_WAIT + 3
                while path.exists() and time.monotonic() < deadline:
                    time.sleep(.2)
                if path.exists():
                    print('管理进程未完成退出，请检查 status 后运行 cleanup', file=sys.stderr)
                    failed = True
                else:
                    path.with_suffix('.stop').unlink(missing_ok=True)
                    print(label, '已停止')
                    failed |= bool(report_ports(record['ports']))
    if not records:
        print('当前范围无登记任务')
    if action == 'status' and not role:
        for proc, name in detected():
            if proc.pid not in tracked:
                print('未纳管（仅提示）', name, 'PID', proc.pid, 'PGID', proc.group)
        print('本机占用', sorted(p for p in bound_ports() if p[1] in (8787,8788,56301,56401)))
    return int(failed)


if __name__ == '__main__':
    STATE.mkdir(mode=0o700, parents=True, exist_ok=True)
    if sys.argv[1:2] == ['run']:
        sys.exit(supervise(sys.argv[2], sys.argv[3:]))
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=('status','stop','cleanup'))
    parser.add_argument('role', nargs='?', choices=ROLES)
    args = parser.parse_args()
    sys.exit(control(args.action, args.role))
