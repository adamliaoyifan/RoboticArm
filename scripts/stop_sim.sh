#!/usr/bin/env bash
set -euo pipefail
exec /usr/bin/python3 - "$@" <<'PY'
"""Stop a MuJoCo launch session without searching for other stacks."""
import argparse
import os
from pathlib import Path
import signal
import time


parser = argparse.ArgumentParser(prog='stop_sim.sh', description=__doc__, allow_abbrev=False)
parser.add_argument('--owned-pgid', type=int, help='Process group created by the calling supervisor')
parser.add_argument('--pidfile', type=Path, default=os.getenv('ELFIN_SIM_PIDFILE', '/tmp/elfin_humble_sim.pid'))
parser.add_argument('--wait', type=int, default=os.getenv('WAIT_INT', '12'))
args = parser.parse_args()
pidfile = args.pidfile
group = args.owned_pgid


def recorded():
    if pidfile.is_symlink():
        parser.error('refusing a symlink pidfile')
    try:
        return pidfile.read_text().strip()
    except FileNotFoundError:
        return None


if group is None:
    value = recorded()
    if value is None:
        print('stop_sim: no launch pidfile, no leftover stack targeted')
        raise SystemExit(0)
    if not value.isdecimal():
        parser.error('invalid launch pidfile')
    group = int(value)
if not 1 < group <= 2**31-1:
    parser.error('invalid process group')


def process_stat(pid):
    try:
        return (Path('/proc') / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()
    except (FileNotFoundError, ProcessLookupError):
        return None


ancestor = os.getpid()
while ancestor > 1:
    info = process_stat(ancestor)
    if not info:
        break
    if int(info[2]) == group:
        parser.error('refusing a supervisor process group')
    ancestor = int(info[1])


def active():
    for proc in Path('/proc').iterdir():
        if proc.name.isdigit():
            info = process_stat(proc.name)
            if info and info[0] not in ('Z', 'X') and int(info[2]) == group:
                if int(info[3]) != group:
                    parser.error('launch must own a dedicated session')
                return True
    return False


if args.owned_pgid is None and active():
    leader = Path('/proc') / str(group)
    try:
        argv = (leader/'cmdline').read_bytes().split(b'\0')
    except (FileNotFoundError, ProcessLookupError):
        parser.error('unverified launch leader, supply the owned group explicitly')
    if argv[1:4] != [b'-u', b'-m', b'luggage_newton.bridge'] or b'mujoco' not in argv:
        parser.error('pidfile does not identify a MuJoCo bridge')

for sig, wait in ((signal.SIGINT, args.wait), (signal.SIGTERM, int(os.getenv('WAIT_TERM', '4'))),
                  (signal.SIGKILL, 2)):
    if not active():
        break
    try:
        os.killpg(group, sig)
    except ProcessLookupError:
        break
    deadline = time.monotonic() + wait
    while time.monotonic() < deadline and active():
        time.sleep(.2)
if active():
    raise SystemExit(f'stop_sim: group {group} still running')
if recorded() == str(group):
    pidfile.unlink(missing_ok=True)
print(f'stop_sim: owned process group {group} stopped')
PY
