import numpy as np
import pytest
from pathlib import Path

from research.newton_scene.pickup_support import platform_stl, prepare, score

ASSETS = Path.home()/'.local/share/elfin-assets/newton/a5-492adf93-v1'


@pytest.fixture
def package():
    if not (ASSETS/'release.json').exists():
        pytest.skip('Newton asset package unavailable')
    return ASSETS


def test_platform_preserves_each_face_and_winding():
    points = np.random.default_rng(57).random((12,3,3))
    raw = platform_stl(points)
    assert int.from_bytes(raw[80:84], 'little') == 12
    reconstructed = np.ndarray((12,3,3), dtype="<f4", buffer=raw, offset=96, strides=(50,12,4))
    np.testing.assert_array_equal(reconstructed, points.astype("<f4"))


def test_reject_missing_plane():
    with pytest.raises(ValueError, match="deck"):
        platform_stl(np.ones((10,3,3)))


def test_reject_foreign_support_source(tmp_path):
    (tmp_path/"runtime.json").write_text('{"loaded": {"floor": "other"}}')
    with pytest.raises(ValueError, match="wrong worker"):
        score(tmp_path, {"sha256":{"floor":"expected"}}, {})


def test_asymmetric_feet_can_lower_the_centre_without_penetration():
    from scipy.spatial.transform import Rotation
    from research.newton_scene.pickup_support import support_geometry

    angle = np.arctan2(.003, .4)
    points = np.array([[x, y, z] for x, base in [(-.2,-.125), (.2,-.122)]
                       for y in (-.1,.1) for z in (base,.125)])
    rotation = Rotation.from_euler("y", angle)
    height = -rotation.apply(points)[:,2].min()
    assert .125 - height > .001
    states = np.array([[0., 0., height, *rotation.as_quat()]])
    deck = np.array([[x, y, z] for x in (-.5,.5) for y in (-.5,.5) for z in (-.1,0.)])
    result = support_geometry(points, deck, states, 0)
    assert result["passed"] and result["equilibrium_height_m"] == pytest.approx(height)
    states[:,2] -= .002
    assert not support_geometry(points, deck, states, 0)["passed"]
    states[:,2] += .002
    states[:,0] += .45
    assert not support_geometry(points, deck, states, 0)["passed"]


@pytest.mark.parametrize('bodies', (2, 3, 4))
def test_staged_prepare_registers_deck(package, tmp_path, bodies):
    from research.newton_scene import candidate_inputs as ci
    spec, _ = prepare(package, tmp_path, 10, bodies=bodies)
    assert spec['instances'] == [f'carryon-{i}' for i in range(bodies)]
    assert spec['cargo_shapes'] == list(range(bodies))
    assert spec['static_first'] is False and spec['common_anchors'] is True
    assert spec['staged_kernels'] == ci.registered_kernels(spec)
    assert spec['staged_kernels']['kernel'] == ci.ROLE_KERNELS[f'{bodies}-0']
    assert spec['staged_kernels']['integrator'] == ci.KERNELS['integrator']
    assert spec['staged_kernels']['contacts_patch'] == ci.ROLE_KERNELS['contacts_patch']
    assert spec['floor_path'] == spec['uld'][-1]
    assert spec['sha256'][spec['floor_path']] == spec['sha256'][str(tmp_path/'pickup_platform.stl')]
    assert spec['poses'][0] == spec['release']
    assert all(pose[2] < 0 for pose in spec['poses'][1:])
    assert len(spec['poses']) == bodies


def test_staged_deck_addition_differs_from_frozen_static_first():
    from research.newton_scene.candidate_inputs import registered_kernels, registration
    deck = registration({'uld': ['pickup_platform.stl']}, 4, False)
    frozen = registration({'uld': [f'uld-{i}' for i in range(64)]}, 4, True)
    assert deck['cargo_shapes'] == [0, 1, 2, 3]
    assert frozen['cargo_shapes'] == [64, 65, 66, 67]
    assert registered_kernels(deck)['kernel'] == registered_kernels(
        {'instances': deck['instances'], 'cargo_shapes': [0, 1, 2, 3]})['kernel']
    with pytest.raises(ValueError, match='unregistered staged capacity 4-64'):
        registered_kernels(frozen)


def test_staged_prepare_rejects_beyond_registered_capacity(package, tmp_path):
    with pytest.raises(ValueError, match='six registered bodies'):
        prepare(package, tmp_path, 10, bodies=7)


def test_staged_prepare_allows_unregistered_mujoco_capacity(package, tmp_path):
    spec, _ = prepare(package, tmp_path, 10, bodies=12, allow_unregistered=True)
    assert len(spec['instances']) == 12
    assert len(spec['poses']) == 12
    assert spec['poses'][0] == spec['release']
    assert all(pose[2] < -49. for pose in spec['poses'][1:])
    assert 'staged_kernels' not in spec
