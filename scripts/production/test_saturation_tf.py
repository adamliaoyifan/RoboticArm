"""Verify archived dynamic TF against the measured step and its frozen robot."""
import gzip
from hashlib import sha256
import json
import math
from pathlib import Path

import pytest
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import deserialize_message, serialize_message
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage

from luggage_newton import step_trace
from luggage_planning.motion.offline_ik import JOINTS, Urdf
from luggage_sim_runtime.sensor_window_progress import SensorWindowProgress
import newton_clock as clock


WORLD = (Path(__file__).resolve().parents[2]/'docs/status/evidence/sim-mainline'
         /'closure_w2_10r.20261224_5feb1513/R06/world')


def join(fk, row, samples):
    stamp = row['sim_ns']
    observer = dict(samples=samples, tf_fk=fk,
                    post=dict(start_ns=stamp + 1, latest_clock_ns=stamp + 1))
    clock._check_observer_step(observer, row, None)
    assert not samples


@pytest.mark.parametrize('shift', [0., 1000.])
def test_r06_rehashed_tf_through_record_reader(tmp_path, shift):
    if not WORLD.is_dir():
        pytest.skip('R06 diagnostics not installed')
    folder = WORLD/'operation/driver/observer_box9'
    chunks = WORLD/step_trace.DIRECTORY
    seq = 124515
    entry = next(e for e in step_trace._entries(chunks) if e['first_seq'] <= seq <= e['last_seq'])
    row = json.loads(step_trace._chunk(chunks, entry).splitlines()[seq - entry['first_seq']])
    record = next(r for r in clock._rows(folder/'index.jsonl')
                  if r['topic'] == '/tf' and r['source_stamp_ns'] == row['sim_ns'])
    with (folder/'cdr.gzblocks').open('rb') as stream:
        stream.seek(record['offset'])
        compressed = stream.read(record['stored_bytes'])
    raw = gzip.decompress(compressed)
    assert sha256(raw).hexdigest() == record['sha256']
    if shift:
        msg = deserialize_message(raw, TFMessage)
        first = next(t for t in msg.transforms if t.child_frame_id == 'elfin_link1')
        first.transform.translation.x += shift
        raw = serialize_message(msg)
        compressed = gzip.compress(raw)
    record.update(offset=0, stored_bytes=len(compressed), raw_bytes=len(raw), sha256=sha256(raw).hexdigest())
    index = (json.dumps(record) + '\n').encode()
    summary = dict(json.loads((folder/'summary.json').read_bytes()),
                   stored_bytes=len(compressed), index_bytes=len(index))
    (tmp_path/'summary.json').write_text(json.dumps(summary))
    (tmp_path/'index.jsonl').write_bytes(index)
    (tmp_path/'cdr.gzblocks').write_bytes(compressed)
    samples = {}
    clock._check_observer(tmp_path, history=SensorWindowProgress(), samples=samples)
    fk = clock._ObserverFK.from_world(WORLD)
    if shift:
        with pytest.raises(ValueError, match='OBSERVER_TF_TRANSLATION'):
            join(fk, row, samples)
    else:
        join(fk, row, samples)


@pytest.fixture
def arm():
    links = ['elfin_base'] + [f'elfin_link{i}' for i in range(1, 7)]
    xml = '<robot name="arm">' + ''.join(f'<link name="{name}"/>' for name in links)
    for i, name in enumerate(JOINTS):
        xml += (f'<joint name="{name}" type="revolute"><parent link="{links[i]}"/>'
                f'<child link="{links[i+1]}"/><origin xyz="0 0 .{i+1}" rpy=".4 -.1 .2"/>'
                '<axis xyz="1 2 2"/></joint>')
    urdf = (xml + '</robot>').encode()
    robot = Urdf(urdf)
    row = dict(sim_ns=10**9, dt_ns=10**7, received_ns=10, q=[.125, -.7, 0., 2., -math.pi, math.pi])
    msg = TFMessage()
    for i, name in enumerate(JOINTS):
        local = robot.tcp(row['q'], [name])
        t = TransformStamped(child_frame_id=links[i+1])
        t.header.frame_id = links[i]
        t.header.stamp.sec = 1
        v, q = t.transform.translation, t.transform.rotation
        v.x, v.y, v.z = local[:3, 3].tolist()
        q.x, q.y, q.z, q.w = Rotation.from_matrix(local[:3, :3]).as_quat().tolist()
        msg.transforms.append(t)
    return urdf, row, msg


def decode(msg):
    record = dict(topic='/tf', source_stamp_ns=10**9, ros_type=TFMessage.__module__ + '.TFMessage')
    return clock._check_observer_source(record, serialize_message(msg))


def check(arm):
    urdf, row, msg = arm
    join(clock._ObserverFK(urdf), row, {row['sim_ns']: {'/tf': (1., decode(msg))}})


def test_sign_and_message_order_do_not_change_overlapping_samples(arm):
    _, _, msg = arm
    original = decode(msg)
    for t in msg.transforms[::2]:
        q = t.transform.rotation
        q.x, q.y, q.z, q.w = -q.x, -q.y, -q.z, -q.w
    msg.transforms.reverse()
    assert len(original) == 336 and decode(msg) == original
    check(arm)


@pytest.mark.parametrize('index', range(6))
@pytest.mark.parametrize('fault', ['translation', 'rotation', 'step'])
def test_each_link_requires_its_own_position_and_rotation(arm, index, fault):
    _, row, msg = arm
    tf = msg.transforms[index].transform
    if fault == 'translation':
        tf.translation.y += 1e-10
    elif fault == 'rotation':
        q = tf.rotation
        rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]) * Rotation.from_rotvec([1e-9, 0., 0.])
        q.x, q.y, q.z, q.w = rotation.as_quat().tolist()
    else:
        row['q'][index] += 1e-9
    reason = 'OBSERVER_TF_TRANSLATION' if fault == 'translation' else 'OBSERVER_TF_ROTATION'
    with pytest.raises(ValueError, match=reason):
        check(arm)


@pytest.mark.parametrize('fault', ['stamp', 'parent', 'child', 'missing', 'duplicate', 'nan', 'inf', 'norm'])
def test_source_requires_all_six_finite_stamped_edges(arm, fault):
    _, _, msg = arm
    t = msg.transforms[3]
    if fault == 'stamp':
        t.header.stamp.nanosec = 1
    elif fault == 'parent':
        t.header.frame_id = 'world'
    elif fault == 'child':
        t.child_frame_id = 'elfin_link6'
    elif fault == 'missing':
        msg.transforms.pop()
    elif fault == 'duplicate':
        msg.transforms.append(t)
    elif fault == 'nan':
        t.transform.translation.x = math.nan
    elif fault == 'inf':
        t.transform.rotation.w = math.inf
    else:
        t.transform.rotation.w = 2.
    with pytest.raises(ValueError, match='OBSERVER_SOURCE_'):
        check(arm)


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf, True])
def test_nonfinite_or_nonnumeric_joint_is_not_an_angle(arm, bad):
    arm[1]['q'][1] = bad
    with pytest.raises(ValueError, match='OBSERVER_TF_STEP'):
        check(arm)


@pytest.mark.parametrize('fault', ['publisher', 'model', 'topology'])
def test_fk_requires_the_same_frozen_model_as_prepare(tmp_path, arm, fault):
    urdf, _, _ = arm
    changed = urdf.replace(b'parent link="elfin_link3"', b'parent link="elfin_link2"')
    runtime = tmp_path/'operation'
    runtime.mkdir()
    srdf = b'<robot name="arm"/>'
    robot = changed if fault == 'topology' else urdf
    publisher = changed if fault == 'publisher' else robot
    (tmp_path/'transforms.yaml').write_text(yaml.safe_dump(
        dict(robot_state_publisher=dict(ros__parameters=dict(robot_description=publisher.decode())))))
    (runtime/'robot.urdf').write_bytes(robot)
    (runtime/'robot.srdf').write_bytes(srdf)
    model = changed if fault == 'model' else robot
    (runtime/'launch.json').write_text(json.dumps(dict(model_sha256=sha256(model + srdf).hexdigest())))
    with pytest.raises(ValueError, match='OBSERVER_TF_CHAIN' if fault == 'topology' else 'OBSERVER_TF_MODEL'):
        clock._ObserverFK.from_world(tmp_path)
