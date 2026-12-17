"""Check each serialized payload state independently of the provider's cache."""
import csv
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np
from luggage_msgs.msg import DetectionFrame
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation


def check(root, case, name):
    folder = root/case
    events = json.loads((folder/'events.json').read_text())
    assert [e['stage'] for e in events] == (
        ['initial', 'refresh'] + ['operation']*3 + ['revalidation']*3 + ['joint_change', 'joint_restore', 'changed_revision'])
    assert [e['hit'] for e in events] == [False, True] + [False]*3 + [True]*3 + [False]*3
    assert len({e['map_key'] for e in events}) == 1
    assert events[-1]['reason'] == 'STUDY_MAP_CHANGED'
    assert all(e['builds'] == 1 and e['rebuilds'] == 0 and e['lost_cells'] == 0 for e in events)
    assert len({e['phase_key'] for e in events[2:5]}) == 3
    assert [e['phase_key'] for e in events[2:5]] == [e['phase_key'] for e in events[5:8]]
    raw = (folder/'initial.cdr').read_bytes()
    assert raw == (folder/'refresh.cdr').read_bytes()
    baseline = deserialize_message(raw, PlanningScene)
    changed = deserialize_message((folder/'joint_change.cdr').read_bytes(), PlanningScene)
    stamp = changed.robot_state.joint_state.header.stamp
    stamp.nanosec = (stamp.nanosec - 1) % 10**9
    assert changed == baseline
    assert events[8]['phase_key'] != events[0]['phase_key'] == events[9]['phase_key']
    assert events[8]['scene_sha256'] != events[0]['scene_sha256'] == events[9]['scene_sha256']
    archive = Path.home()/'RoboticArm-origin-master/docs/status/evidence/orin-g10-2012'/name
    box = deserialize_message((archive/'frame.cdr').read_bytes(), DetectionFrame).box
    scene = json.loads((folder/'scene.json').read_text())
    reference = Path.home()/'RoboticArm-master/docs/status/evidence/g10-planes-g6/v3/F05C/scene-final'
    prior = json.loads((reference/f'{case}.json').read_text())
    assert scene['inputs'] == prior['inputs']
    assert all(scene['scene'][k] == v for k, v in prior['scene'].items())
    with (root/f'{case}-lost.csv').open() as a, (reference/f'{case}-lost.csv').open() as b:
        assert list(csv.reader(a)) == list(csv.reader(b))
    volume = np.load(folder/'volume.npz')
    raster = np.load(root/f'{case}.npz')
    for layer in ('closed', 'added'):
        assert np.array_equal(volume[layer], raster[layer])
    pick, q = box.pose.position, box.pose.orientation
    target = Rotation.from_quat(scene['quaternion']).apply([0., 0., 1.30 + box.height/2])
    poses = [
        ([pick.x, pick.y, pick.z], [q.x, q.y, q.z, q.w]),
        ([0., 0., box.height/2], [1., 0., 0., 0.]),
        (target + scene['xyz'], scene['quaternion']),
    ]
    digests = json.loads((folder/'revalidation.json').read_text())['digests']
    pairs = {}
    for i, phase in enumerate(('pick', 'carry', 'retreat')):
        raw = (folder/f'{phase}.cdr').read_bytes()
        assert sha256(raw).hexdigest() == digests[i] == events[2+i]['scene_sha256']
        actual = deserialize_message(raw, PlanningScene)
        world = [o for o in actual.world.collision_objects if o.id != box.id]
        assert world == baseline.world.collision_objects
        owned = [o for o in actual.world.collision_objects if o.id == box.id]
        attached = actual.robot_state.attached_collision_objects
        if phase == 'carry':
            assert not owned and len(attached) == 1 and attached[0].link_name == 'suction_contact_frame'
            assert set(attached[0].touch_links) == {'suction_panel', 'suction_contact_frame'}
            obj = attached[0].object
        else:
            assert len(owned) == 1 and not attached
            obj = owned[0]
        assert obj.id == box.id
        assert obj.header.frame_id == ('suction_contact_frame' if phase == 'carry' else 'world')
        assert len(obj.primitives) == len(obj.primitive_poses) == 1
        np.testing.assert_allclose(obj.primitives[0].dimensions,
                                   [box.width+.02, box.depth+.02, box.height], atol=1e-10, rtol=0)
        p, q = obj.primitive_poses[0].position, obj.primitive_poses[0].orientation
        np.testing.assert_allclose([p.x, p.y, p.z], poses[i][0], atol=1e-10, rtol=0)
        np.testing.assert_allclose(abs(np.dot([q.x, q.y, q.z, q.w], poses[i][1])), 1., atol=1e-10)
        acm = actual.allowed_collision_matrix
        index = acm.entry_names.index(box.id)
        allowed = set()
        for j, other in enumerate(acm.entry_names):
            assert acm.entry_values[index].enabled[j] == acm.entry_values[j].enabled[index]
            if acm.entry_values[index].enabled[j]:
                allowed.add(other)
        assert allowed == {'suction_contact_frame', 'suction_panel'}
        before = baseline.allowed_collision_matrix
        for j, a in enumerate(before.entry_names):
            for k, b in enumerate(before.entry_names):
                row = acm.entry_values[acm.entry_names.index(a)]
                assert row.enabled[acm.entry_names.index(b)] == before.entry_values[j].enabled[k]
        pairs[phase] = dict(allowed=sorted(allowed), frame=obj.header.frame_id,
                            translation=[p.x, p.y, p.z], scene_sha256=digests[i])
    (folder/'payload.json').write_text(json.dumps(pairs, indent=2))
    print(case, 'payload, transform, ACM, retained world and replay verified', flush=True)


if __name__ == '__main__':
    check(Path(sys.argv[1]), 'A', '4a25856c93')
    check(Path(sys.argv[1]), 'B', '0dc66dcceb')
