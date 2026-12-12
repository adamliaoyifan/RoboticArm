import hashlib
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import time

import pytest
from ament_index_python.packages import get_package_prefix
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message

EVIDENCE = Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence')
ARCHIVE = EVIDENCE / 'planning_cpp_joint_decision_mvp/20261211/attempt02/offline_failure_replay01'
MODEL = EVIDENCE / 'planning_p0a_self_collision_repair/20261211/gen2/g2r/inputs03_seed0/self_collision'
BINDING = 'c' * 64


def replay(folder, backend, peer=None, *, stalled=False):
    cli = Path(get_package_prefix('luggage_decision_core')) / 'lib/luggage_decision_core/decision_core_cli'
    folder.mkdir()
    request = json.loads((ARCHIVE / 'replay_input.json').read_text())
    request.update(operation='replay_first_attempt', capture_folder=str(folder / 'capture'),
                   failure_path=str(folder / 'route.cdr'), motion_backend=backend,
                   motion_binding_sha256=BINDING)
    broker, child = socket.socketpair()
    env = dict(os.environ, ELFIN_MOTION_FD=str(child.fileno()))
    with broker, child, (folder / 'stderr').open('w') as log, subprocess.Popen(
            [cli, MODEL / 'model.urdf', MODEL / 'model.srdf'], pass_fds=(child.fileno(),),
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, env=env) as process:
        child.close()
        broker.settimeout(6)
        ready = json.loads(process.stdout.readline())
        start = time.monotonic()
        if stalled:
            start -= 10 - ready['certification_reserve_s'] - ready['response_reserve_s'] - 1.
        request['request_start_steady_s'] = start
        process.stdin.write((json.dumps(request) + '\n').encode())
        process.stdin.flush()
        try:
            if peer:
                peer(broker)
            raw, _ = process.communicate(timeout=3 if stalled else 10)
            assert process.returncode == 0
            (folder / 'response.json').write_bytes(raw)
            return json.loads(raw)
        finally:
            if process.poll() is None:
                process.kill()


def query(broker):
    def read(n):
        data = bytearray()
        while len(data) < n:
            block = broker.recv(n - len(data))
            assert block
            data.extend(block)
        return bytes(data)
    sizes = struct.unpack('!II', read(8))
    header, cdr = map(read, sizes)
    meta = json.loads(header)
    assert meta['version'] == 1 and meta['motion_binding_sha256'] == BINDING
    assert meta['scene_sha256'] == hashlib.sha256(cdr).hexdigest()
    assert time.monotonic() < meta['deadline_monotonic'] <= time.monotonic() + 10
    reply = dict(identity=hashlib.sha256(header + cdr).hexdigest(), success=True, reason='fixture',
                 joint_names=meta['joint_names'], positions=[meta['start'], meta['goal']])
    return meta, deserialize_message(cdr, PlanningScene), reply


def send(broker, response):
    raw = json.dumps(response).encode()
    broker.sendall(struct.pack('!I', len(raw)) + raw)


def test_both_legs_use_exact_scenes_raw_goals_and_common_checks(tmp_path):
    native = replay(tmp_path / 'native', 'traditional')
    assert native['complete'] and native['motion_queries'] == []
    assert native['opening_crossing']['minimum_clearance_m'] > 0.
    paths = native['last_route_diagnostics']
    probes = [p['solution'] for p in native['attempts'][0]['endpoint_probes'] if p['valid']]
    requests = []

    def peer(broker):
        for leg, phase in ((0, 'align'), (3, 'carry')):
            meta, scene, reply = query(broker)
            requests.append(meta)
            assert meta['phase'] == phase
            assert meta['goal'] == probes[0 if leg == 0 else -3]
            assert meta['guides'] == ([] if leg == 0 else probes[3:-3])
            assert bool(scene.robot_state.attached_collision_objects) == (leg == 3)
            if leg == 0:
                acm = scene.allowed_collision_matrix
                world = {item.id for item in scene.world.collision_objects}
                allowed = {(name, other) for name, row in zip(acm.entry_names, acm.entry_values)
                           if name in world for other, yes in zip(acm.entry_names, row.enabled) if yes}
                assert allowed == {('robot_pedestal', 'elfin_base')}
            reply['positions'] = [meta['start'], *paths[leg]['knots'][1:-1], meta['goal']]
            reply['positions'][-1][0] += .0005
            send(broker, reply)

    result = replay(tmp_path / 'external', 'curobo', peer)
    assert result['complete'] and not result['execution_authority']
    assert result['opening_crossing']['valid']
    assert result['motion_binding_sha256'] == BINDING
    assert result['motion_backend'] == 'curobo'
    assert requests[0]['query_id'] != requests[1]['query_id']
    assert [row['success'] for row in result['motion_queries']] == [True, True]
    for leg in (0, 3):
        assert paths[leg]['knots'][-1] == probes[0 if leg == 0 else -3]
        assert result['last_route_diagnostics'][leg]['knots'][-1] == probes[0 if leg == 0 else -3]
        assert result['last_route_diagnostics'][leg]['sampled_states'] > 0
    for leg in (1, 2, 4, 5):
        assert result['last_route_diagnostics'][leg]['knots'] == paths[leg]['knots']

    def tilted_peer(broker):
        _, _, align = query(broker)
        align['positions'][1:1] = paths[0]['knots'][1:-1]
        send(broker, align)
        _, _, carry = query(broker)
        tilted = carry['positions'][0].copy()
        tilted[4] -= .6
        carry['positions'].insert(1, tilted)
        send(broker, carry)

    refused = replay(tmp_path / 'tilted', 'curobo', tilted_peer)
    assert not refused['complete'] and refused['attempts'][0]['completed_legs'] == 3
    assert 'ROUTE_TILT_UNPROVEN' in refused['reason']


@pytest.mark.parametrize('fault', ['deny', 'identity', 'winding', 'joint_names', 'typed', 'size', 'read', 'write'])
def test_denial_and_protocol_errors_cannot_select_native_alignment(tmp_path, fault):
    def peer(broker):
        if fault == 'write':
            return
        _, _, reply = query(broker)
        if fault == 'read':
            return
        if fault == 'size':
            broker.sendall(struct.pack('!I', (4 << 20) + 1))
            return
        if fault == 'deny':
            reply.update(success=False, positions=[])
        elif fault == 'identity':
            reply['identity'] = 'a' * 64
        elif fault == 'joint_names':
            reply['joint_names'].reverse()
        elif fault == 'typed':
            reply['positions'][0][0] = False
        elif fault == 'winding':
            reply['positions'][-1][0] += 6.283185307179586
        send(broker, reply)

    result = replay(tmp_path / fault, 'curobo', peer, stalled=fault in ('read', 'write'))
    assert not result['complete'] and not result['execution_authority']
    row, = result['motion_queries']
    assert not row['success'] and row['phase'] == 'align'
    if fault == 'deny':
        assert result['attempts'][0]['completed_legs'] == 0
    else:
        assert result['status'] == 'INPUT_INVALID'
    if fault in ('read', 'write'):
        assert row['reason'] == 'MOTION_DEADLINE'
