import numpy as np
import pytest
import trimesh

from luggage_newton.lidar import replay_scan
from research.packing_newton.sensors.live_scene import LiveScene, _Part


@pytest.mark.parametrize("ms", [5, 10])
def test_ray_time_and_moving_occlusion(ms):
    scene = LiveScene.__new__(LiveScene)
    scene.base = np.eye(4)
    scene.scan_range = (.1, 10.)
    scene.range_resolution = .001
    scene._carryon_parts = []
    mesh = trimesh.creation.box([.1, .2, .2])
    back = mesh.copy().apply_translation([2.05, 0., 0.])
    scene._parts = [_Part("back", back, [0, 0, 0]), _Part("front", mesh, [0, 0, 0], lambda s: s["front"])]
    states = []
    for t in range(0, 101, ms):
        pose = np.eye(4)
        pose[:3, 3] = [1.05, t/100., 0.]
        states.append(dict(sim_ns=t*10**6, epoch=1, dt_ns=ms*10**6,
                           front=pose, base_fk={"livox_frame": np.eye(4)}))
    offsets = np.array([10_100_000, 9_900_000, 0])
    rays = np.tile([1., 0., 0.], (3, 1))
    stamps, hits = replay_scan(scene, states, offsets, rays)
    np.testing.assert_array_equal(stamps, sorted(offsets))
    np.testing.assert_allclose(hits[:, 0], [1., 1., 2.])
    for key in ("sim_ns", "epoch"):
        with pytest.raises(ValueError):
            replay_scan(scene, [states[0], dict(states[1], **{key: 0}), *states[2:]], offsets, rays)


def test_housing_encloses_emitter_but_blind_obstacle_still_occludes():
    scene = LiveScene.__new__(LiveScene)
    scene.base = np.eye(4)
    scene.scan_range = (.1, 10.)
    scene.range_resolution = .001
    scene._carryon_parts = []
    box = trimesh.creation.box([.04, .04, .04])
    scene._parts = [_Part("mid360_mount_frame", box, [0]*3),
                    _Part("wall", box.copy().apply_translation([1.02, 0., 0.]), [0]*3)]
    state = dict(base_fk={"livox_frame": np.eye(4)})
    args = ([state, state], [[1., 0., 0.]], [.5])
    np.testing.assert_allclose(scene.scan_motion(*args), [[1., 0., 0.]])
    scene._parts.append(_Part("arm", box.copy().apply_translation([.06, 0., 0.]), [0]*3))
    assert np.isinf(scene.scan_motion(*args)).all()


def test_rotating_sensor_hits_wall_at_intermediate_yaw():
    from scipy.spatial.transform import Rotation
    scene = LiveScene.__new__(LiveScene)
    scene.base = np.eye(4)
    scene.scan_range = (.1, 10.)
    scene.range_resolution = .001
    scene._carryon_parts = []
    wall = trimesh.creation.box([.1, 5., 1.]).apply_translation([1.05, 0., 0.])
    scene._parts = [_Part("wall", wall, [0]*3)]
    start, end = np.eye(4), np.eye(4)
    end[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    hits = scene.scan_motion([dict(base_fk={"livox_frame": start}), dict(base_fk={"livox_frame": end})],
                             [[1., 0., 0.]], [.5])
    np.testing.assert_allclose(hits, [[1.414, 0., 0.]])


@pytest.mark.parametrize("ms", [5, 10])
def test_online_crossing_edge_and_exact_wire_stamps(ms, tmp_path):
    import hashlib
    import json
    from test_newton_lidar import _Node, Lidar, make_state, lidar_frames, points
    scene = LiveScene.__new__(LiveScene)
    scene.base = np.eye(4)
    scene.scan_range = (.1, 10.)
    scene.range_resolution = .001
    scene._carryon_parts = []
    mesh = trimesh.creation.box([.1, .2, .2])
    scene._parts = [_Part("back", mesh.copy().apply_translation([2.05,0.,0.]), [0]*3),
                    _Part("front", mesh, [0]*3, lambda s: s["front"])]
    node = _Node()
    publisher = Lidar(node,scene,tmp_path,ray_timing="per_ray", h_min=-1e-7,h_max=1e-7,
                      v_min=-1e-7,v_max=1e-7)
    for t in range(100,201,ms):
        state = make_state(t//ms,t*10**6,dt_ns=ms*10**6,base_fk={"livox_frame":np.eye(4)})
        state["front"] = np.eye(4)
        state["front"][:3,3] = [1.05,(t-100)/200.,0.]
        publisher.step(state)
    publisher.close()
    msg, = lidar_frames(node)
    buf = points(msg)
    assert len(np.unique(buf["timestamp"]))==18432
    dt = buf["timestamp"]-100_000_000
    assert np.all(buf["x"][dt<19_990_000]==1.) and np.all(buf["x"][dt>20_010_000]==2.)
    record = json.loads((tmp_path/"lidar_frames.jsonl").read_text())
    assert record["wire_sha256"]==hashlib.sha256(msg.data).hexdigest()


def test_staged_visibility_changes_only_at_arrival():
    scene = LiveScene.__new__(LiveScene)
    scene.base = np.eye(4)
    scene.scan_range = (.1,10.)
    scene.range_resolution = .001
    scene._carryon_parts = [0,1]
    scene._parts = [_Part(str(x),trimesh.creation.box([.1,.1,.1]).apply_translation([x,0.,0.]),
                          [0]*3) for x in (2.05,1.05)]
    states = [dict(arrival=dict(generation=g),bodies=[[],[]],base_fk={"livox_frame":np.eye(4)})
              for g in (1,3,3)]
    hits = scene.scan_motion(states,[[1.,0.,0.]]*2,[.999,1.])
    np.testing.assert_allclose(hits[:,0],[2.,1.])


def test_online_epoch_drops_partial_acquisition_without_referring_to_a_payload(tmp_path):
    import json
    from test_newton_lidar import _Node, Lidar, make_state
    publisher = Lidar(_Node(),LiveScene.__new__(LiveScene),tmp_path,ray_timing="per_ray")
    publisher.step(make_state(1,10_000_000))
    publisher.step(make_state(2,20_000_000,epoch=2))
    publisher.close()
    event=json.loads((tmp_path/"lidar_frames.jsonl").read_text())
    assert event["event"]=="epoch_reset" and "wire_sha256" not in event
