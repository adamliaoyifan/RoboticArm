import numpy as np
import pytest

from research.newton_scene.motion_replay import check_joints


def test_wrap_inside_urdf_limits_is_still_a_jump():
    q = np.zeros((2, 6))
    q[:, 0] = [3., -3.]
    with pytest.raises(ValueError, match="winding"):
        check_joints(q, [(-6.28, 6.28)]*6)


def test_collision_is_rejected_when_an_obstacle_moves_into_the_path():
    import trimesh
    from research.newton_scene.motion_clearance import MeshDistances

    points = trimesh.creation.box().triangles.reshape(-1, 3)
    scene = MeshDistances({"moving": points, "fixed": points}, [("moving", "fixed")])
    frame = np.eye(4)
    frame[0, 3] = 2.
    assert scene.closest({"moving": frame})["gap_m"] == pytest.approx(1.)
    frame[0, 3] = .9
    hit = scene.closest({"moving": frame})
    assert hit["gap_m"] == 0
    assert hit["points"][0] == hit["points"][1]
    point = np.asarray(hit["points"][0])
    for centre in (frame[:3, 3], np.zeros(3)):
        assert np.max(abs(point - centre)) == pytest.approx(.5)


def test_restored_pair_cannot_be_exempted():
    from itertools import product
    from research.newton_scene.motion_clearance import checked_pairs

    tools = list(product("abcd", "123456"))
    with pytest.raises(ValueError, match="missing tool"):
        checked_pairs("abcd123456", "abcd123456", {frozenset("c2")}, tools)


def test_triangle_tree_matches_exhaustive_pairs_under_rotation():
    import newton_distance as native
    from scipy.spatial.transform import Rotation
    rng = np.random.default_rng(67)
    points = rng.normal(size=(39, 3))
    full = native.Tree(points)
    leaves = [native.Tree(p) for p in np.split(points, 13)]
    for shift in (0.5, 3., 6.):
        rotation = Rotation.random(random_state=rng).as_matrix().tolist()
        offset = [shift, 0., 0.]
        d, a, b = native.distance(full, full, rotation, offset, np.inf)
        expected = min(native.distance(x, y, rotation, offset, np.inf)[0]
                       for x in leaves for y in leaves)
        assert d == pytest.approx(expected, abs=1e-12)
        if d:
            assert np.linalg.norm(np.subtract(a, b)) == pytest.approx(d)


def test_closest_matches_cold_queries_after_rotation_and_abrupt_motion():
    from scipy.spatial.transform import Rotation
    import trimesh
    from research.newton_scene.motion_clearance import MeshDistances

    vertices = trimesh.creation.box([.6, .1, .1]).triangles.reshape(-1, 3)
    geometry = {k: vertices for k in ('arm', 'base', 'tool')}
    pairs = [('arm', 'base'), ('arm', 'tool')]
    scene = MeshDistances(geometry, pairs)
    base = np.eye(4)
    base[2, 3] = .19
    for angle in (0, .01, .03, .1, .5, .8, 1.2, 1.5, .15, 0):
        tool = np.eye(4)
        tool[:3, :3] = Rotation.from_euler('y', angle).as_matrix()
        tool[2, 3] = .32
        poses = {'base': base, 'tool': tool}
        hit = scene.closest(poses)
        expected = MeshDistances(geometry, pairs).closest(poses)
        assert hit['pair'] == expected['pair']
        assert hit['gap_m'] == pytest.approx(expected['gap_m'], abs=1e-12)
        if hit['gap_m'] > 0:
            assert np.linalg.norm(np.subtract(*hit['points'])) == pytest.approx(hit['gap_m'])


def test_stale_transforms_fail_before_distance_evaluation(tmp_path, monkeypatch):
    from research.newton_scene import motion_clearance as clearance

    monkeypatch.setattr(clearance, "surfaces", lambda *_: {})
    (tmp_path/"fk").mkdir()
    (tmp_path/"fk/scene.srdf").write_text("<robot/>")
    np.savez(tmp_path/"world.npz", names=["tool"], stamps=[1])
    with pytest.raises(ValueError, match="stale transforms"):
        clearance.check_path(tmp_path, {"frames": {"container_link": np.eye(4)}},
                             [{"sim_ns": 2}], tmp_path, [])

def test_repeated_body_query_reuses_only_current_arm_and_fixed_geometry(monkeypatch):
    import newton_distance as native
    import trimesh
    from research.newton_scene.motion_clearance import MeshDistances, clearance

    vertices = trimesh.creation.box().triangles.reshape(-1, 3)
    geometry = {k: vertices for k in ('arm', 'base', 'carryon')}
    scene = MeshDistances(geometry, [('arm', 'base'), ('arm', 'carryon')])
    original = native.distance
    calls = []

    def counted(a, b, *args):
        calls.append(b)
        return original(a, b, *args)

    monkeypatch.setattr(native, 'distance', counted)
    base = np.eye(4)
    base[0, 3] = 1.2
    poses = [[x, 0., 0., 0., 0., 0., 1.] for x in (4., .98, 3., .9)]
    row = dict(seq=3, sim_ns=30, pose=poses[2], arrival=dict(generation=5),
               bodies=[p+[0.]*6 for p in poses])
    hit = clearance(scene, {'base': base}, np.eye(4), row)
    assert hit['body'] == 1 and hit['gap_m'] == 0.
    assert calls.count(scene.objects['base']) == 1
    row['bodies'][1][0] = 2.
    hit = clearance(scene, {'base': base}, np.eye(4), row)
    assert hit['pair'] == ['arm', 'base']
    assert hit['gap_m'] == pytest.approx(.2)
    base[0, 3] = .95
    assert clearance(scene, {'base': base}, np.eye(4), row)['gap_m'] == 0.
