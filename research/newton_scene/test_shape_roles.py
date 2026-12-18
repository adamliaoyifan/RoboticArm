from types import SimpleNamespace
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from research.newton_scene.shape_roles import registry


def example():
    def array(a):
        return SimpleNamespace(numpy=lambda: np.array(a))

    mesh = SimpleNamespace(indices=[0, 1, 2], vertices=np.eye(3))
    identity = [0., 0., 0., 0., 0., 0., 1.]
    pose = [.01, .02, 0., 0., 0., .6, .8]
    model = SimpleNamespace(shape_body=array([-1, 2, 1, 0, 1]), shape_source=[mesh]*5,
                            body_count=3, shape_transform=array([identity]*4+[pose]),
                            shape_scale=array(np.ones((5, 3))), body_com=array(np.zeros((3, 3))))
    return model, dict(cargo='carryon', uld=['floor'], instances=['a', 'b', 'c'])


def test_instances_and_local_frames():
    model, info = example()
    shapes = registry(model, info)
    assert [s.instance for s in shapes] == ['uld', 'c', 'b', 'a', 'b']
    expected = Rotation.from_quat([0, 0, .6, .8]).apply(np.eye(3)) + [.01, .02, 0]
    np.testing.assert_allclose(shapes[4].vertices(model.shape_source[4]), expected, atol=1e-7)
    np.testing.assert_array_equal(shapes[2].vertices(model.shape_source[2]), np.eye(3))


@pytest.mark.parametrize('defect', ['instance', 'scale', 'body', 'shape', 'mesh', 'pose', 'com'])
def test_reject_uncertain_mapping(defect):
    model, info = example()
    if defect == 'instance':
        info['instances'][2] = 'b'
    elif defect == 'scale':
        model.shape_scale.numpy = lambda: np.full((5, 3), .001)
    elif defect == 'body':
        model.shape_body.numpy = lambda: np.array([-1, 2, 1, 0, 3])
    elif defect == 'shape':
        info['cargo_shapes'] = [0, 1, 2, 3]
    elif defect == 'mesh':
        model.shape_source[2] = None
    elif defect == 'pose':
        model.shape_transform.numpy = lambda: np.zeros((5, 7))
    else:
        model.body_com.numpy = lambda: np.ones((3, 3))
    with pytest.raises(ValueError):
        registry(model, info)


def multi(n):
    def array(a):
        return SimpleNamespace(numpy=lambda: np.array(a))

    mesh = SimpleNamespace(indices=[0, 1, 2], vertices=np.eye(3))
    identity = [0., 0., 0., 0., 0., 0., 1.]
    model = SimpleNamespace(shape_body=array([-1, *range(n - 1, -1, -1)]),
                            shape_source=[mesh]*(n + 1), body_count=n,
                            shape_transform=array([identity]*(n + 1)),
                            shape_scale=array(np.ones((n + 1, 3))),
                            body_com=array(np.zeros((n, 3))))
    return model, dict(cargo='carryon', uld=['floor'], instances=[f'a{i}' for i in range(n)])


def test_registry_bounds_staged_capacity_at_six_bodies():
    model, info = multi(6)
    assert [s.body for s in registry(model, info)] == [-1, 5, 4, 3, 2, 1, 0]
    with pytest.raises(ValueError):
        registry(*multi(7))


def sample():
    info = dict(instances=['a', 'b'], cargo='bag', uld=['floor'], floor_path='floor',
                dt=.005, gravity_m_s2=[0., 0., -9.8], mass_kg=8., inertia_kg_m2=[1.]*3,
                cargo_shapes=[1, 2], contact_max=4)
    info['shape_receipt'] = [dict(index=k, instance=name, body=body, source=source,
                                 pose=[0., 0., 0., 0., 0., 0., 1.])
                             for k, (name, body, source) in enumerate(
                                 [('uld', -1, 'floor'), ('b', 1, 'bag'), ('a', 0, 'bag')])]
    state = np.zeros((2, 27))
    state[:, [6, 19]] = 1.
    state[:, [2, 15]] = [.375, .125]
    state[0, -1] = 2
    raw = np.zeros((2, 19))
    raw[:, :2] = [[0, 1], [1, 2]]
    raw[:, 4] = [0., .125]
    raw[:, 7] = -.125
    raw[:, 10] = 1.
    raw[:, 15] = [-156.8, -78.4]
    return info, state, raw


def test_raw_static_first_with_swapped_cargo_ids():
    from research.newton_scene.body_balance import balance
    from research.newton_scene.shape_roles import ordered_contacts
    info, state, raw = sample()
    rows, swap = ordered_contacts(info, raw)
    assert swap.all()
    assert np.array_equal(rows[:, :2], [[1, 2], [0, 1]])
    assert np.array_equal(rows[:, 15], [156.8, 78.4])
    assert balance(info, state, raw)['passed']
    raw[1, 15] *= -1
    assert not balance(info, state, raw)['passed']


@pytest.mark.parametrize('defect', ['body', 'missing', 'count', 'overflow', 'unknown', 'floor'])
def test_no_score_with_broken_receipt_or_rows(defect):
    from research.newton_scene.body_balance import balance
    info, state, raw = sample()
    if defect == 'body':
        info['shape_receipt'][1]['body'] = 0
    if defect == 'missing':
        raw = raw[:-1]
    if defect == 'count':
        state[0, -1] = 1.9
    if defect == 'overflow':
        info['contact_max'] = 1
    if defect == 'unknown':
        raw[0, 0] = -1
    if defect == 'floor':
        info['floor_path'] = 'roof'
    with pytest.raises(ValueError):
        balance(info, state, raw)
