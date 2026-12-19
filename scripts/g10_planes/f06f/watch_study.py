"""Test-only boundary listener for the isolated Python study process."""
import csv
from functools import wraps
from pathlib import Path
import sys
from time import monotonic_ns
from unittest.mock import patch

KINDS = ('registration', 'execution', 'vacuum', 'map_commit')


def classify(method, endpoint):
    if method == 'issue' or endpoint == '/joint_operation/prepare':
        return 'registration'
    if method == 'send_goal_async' or 'execute' in endpoint or 'controller' in endpoint:
        return 'execution'
    if 'vacuum' in endpoint:
        return 'vacuum'
    if endpoint == '/uld_occ_observer/read_cargo_geometry':
        return 'other'
    if any(word in endpoint for word in ('commit', 'add_placed', 'apply_planning_scene',
            'integrate_observation', 'reset_observation', 'cargo', 'planning_scene_world')):
        return 'map_commit'
    return 'other'


def observe(cls, method, field, writer):
    original = getattr(cls, method)

    @wraps(original)
    def intercepted(port, *args, **kwargs):
        name = getattr(port, field, '')
        writer.writerow((monotonic_ns(), method, name, classify(method, name)))
        return original(port, *args, **kwargs)

    return patch.object(cls, method, intercepted)


def monitor(node_main, output):
    from rclpy.action import ActionClient
    from rclpy.client import Client
    from rclpy.publisher import Publisher
    from luggage_planning.joint_operation.issuance import IssuedOperationRegistry

    with output.open('x', buffering=1) as stream:
        writer = csv.writer(stream)
        writer.writerow(('ns', 'method', 'endpoint', 'kind'))
        with (observe(IssuedOperationRegistry, 'issue', '', writer),
              observe(ActionClient, 'send_goal_async', '_action_name', writer),
              observe(Client, 'call_async', 'srv_name', writer),
              observe(Publisher, 'publish', 'topic_name', writer)):
            node_main()


def check_effects(directory, registrations):
    with (directory/'calls.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert any(row['endpoint'] == '/get_planning_scene' for row in rows)
    sentinels = [('issue', ''), ('send_goal_async', '/joint_operation/execute'),
                 ('call_async', '/vacuum/command_v2'), ('call_async', '/apply_planning_scene')]
    with (directory/'side_effects.csv').open('x') as stream:
        writer = csv.writer(stream)
        writer.writerow(('kind', 'actual', 'offline_sentinel'))
        for kind, args in zip(KINDS, sentinels, strict=True):
            count = sum(row['kind'] == kind for row in rows)
            if kind == 'registration':
                count += registrations
            writer.writerow((kind, count, int(classify(*args) == kind)))
            assert not count and classify(*args) == kind, kind


if __name__ == '__main__':
    from luggage_planning.joint_operation.study_node import main
    monitor(main, Path(sys.argv.pop(1)))
