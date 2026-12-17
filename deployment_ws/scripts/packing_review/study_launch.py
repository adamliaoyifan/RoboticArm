"""Scope each terminal to a live local G10 graph and its native checkpoint."""
import argparse
from contextlib import contextmanager
from datetime import datetime
import fcntl
from hashlib import sha256
import json
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
SCENE = ROOT/'src/luggage_description/config/scene_tf_site_20261210.yaml'


def installed():
    from ament_index_python.packages import get_package_prefix
    from luggage_msgs.srv import PrepareStudy
    from rclpy.type_support import check_for_type_support
    from luggage_planning.deploy import study_session
    from luggage_planning.joint_operation import study_node

    for package, module in [('luggage_planning', study_node), ('luggage_planning', study_session),
                            ('luggage_msgs', sys.modules[PrepareStudy.__module__])]:
        prefix = ROOT/'install'/package
        if Path(get_package_prefix(package)).resolve() != prefix or not Path(module.__file__).resolve().is_relative_to(prefix):
            raise ValueError('STUDY_OVERLAY_MISMATCH ' + package)
    check_for_type_support(PrepareStudy)


def pin(folder, scene=SCENE):
    from luggage_mapping.prescan import load_bundle
    meta = load_bundle(folder, scene)
    return dict(domain=int(os.getenv('ROS_DOMAIN_ID', '7')), checkpoint=meta['checkpoint_sha256'],
                revision=meta['identity']['map_revision'], model=meta['model_sha256'])


def registry(role):
    directory = Path(os.environ.get('XDG_RUNTIME_DIR') or Path.home()/'.cache')/'g10-study'
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    return directory/(sha256(os.fsencode(ROOT)).hexdigest()[:12]+'-'+role)


def active(role):
    path = registry(role)
    with path.open('a+') as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            stream.seek(0)
            return json.load(stream)
    raise ValueError('STUDY_NOT_RUNNING ' + role)


def matching(role, expected):
    record = active(role)
    for key, value in expected.items():
        if record.get(key) != value:
            raise ValueError('STUDY_MISMATCH ' + key)
    return record


@contextmanager
def register(role, record):
    with registry(role).open('a+') as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise ValueError('STUDY_ALREADY_RUNNING ' + role) from error
        stream.truncate(0)
        json.dump(record, stream)
        stream.flush()
        yield stream


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument('prescan', type=Path)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    installed()
    identity = pin(args.prescan)
    run = Path.home()/'robotarm_bags'/datetime.now().strftime('plan_g10_%Y%m%d_%H%M%S_%f')
    command = [str(HERE/'orin_plan.sh'), '--pickup-policy', 'g10', '--g10-camera',
               '--prescan', str(args.prescan.resolve()), '--pickup-region',
               str(HERE.parent/'config/g10_pickup.yaml'), '--run-dir', str(run)]
    print('G10 只读选面 /g10/study/prepare', identity, flush=True)
    if args.dry_run:
        os.execv(command[0], [*command, '--dry-run'])
    try:
        current = active('local')
    except json.JSONDecodeError as exc:
        raise ValueError('STUDY_REGISTRY_NOT_READY') from exc
    except ValueError:
        current = None
    if current:
        matching('local', identity)
        print('复用已启动的选面服务，仍须 packing.sh 检查', current['run'])
        return
    with register('local', dict(identity, run=str(run))) as lock:
        # The existing acceptance supervisor inherits the lock for its lifetime.
        os.set_inheritable(lock.fileno(), True)
        os.environ['G10_STUDY_RUN'] = str(run)
        os.execv(command[0], command)


if __name__ == '__main__':
    try:
        main()
    except (ImportError, ValueError, OSError) as exc:
        raise SystemExit(f'只读求解启动失败 {exc}') from exc
