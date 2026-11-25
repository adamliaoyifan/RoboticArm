"""Boundary shadows and rigid scene transforms, without simulated map writes."""
import numpy as np
from types import SimpleNamespace as NS
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation

from luggage_planning.geometry.observation_intents import entry_intent_pool
from luggage_planning.geometry.observation_view_inputs import ObservationViewInputs, remaining_unknown_sample


def test_thin_unknown_strip_is_sampled_before_domain_decimation():
    dimensions = (75, 99, 74)
    states = np.ones(np.prod(dimensions), dtype=np.uint8)
    active = np.ones(len(states), dtype=bool)
    # Unknowns are off the old lattice; inactive cells cannot contribute gain.
    keys = np.array([1, 76, 151, 226])
    states[keys] = 0
    active[keys[-1]] = False
    sampled = remaining_unknown_sample(states, active, dimensions)
    flat = sampled[:, 0]+dimensions[0]*(sampled[:, 1]+dimensions[1]*sampled[:, 2])
    assert flat.tolist() == keys[:-1].tolist()


def test_unknown_sample_is_bounded_deterministic_and_handles_completion():
    dims = (20, 20, 20)
    states = np.zeros(np.prod(dims), dtype=np.uint8)
    active = np.ones(len(states), dtype=bool)
    first = remaining_unknown_sample(states, active, dims)
    assert 0 < len(first) <= 1200
    np.testing.assert_array_equal(first, remaining_unknown_sample(states, active, dims))
    assert remaining_unknown_sample(states+1, active, dims).shape == (0, 3)


def make_pool(rotation, translation, scale=1.):
    corners = np.array([[0., -1., -.5], [0., 1., -.5],
                        [0., 1., .5], [0., -1., .5]])*scale
    axes = rotation.apply(np.eye(3))
    corners = rotation.apply(corners)+translation
    baseline = PoseStamped()
    baseline.header.frame_id = 'world'
    eye = rotation.apply([2.*scale, 0., 0.])+translation
    baseline.pose.position.x, baseline.pose.position.y, baseline.pose.position.z = map(float, eye)
    baseline.pose.orientation.w = 1.
    return entry_intent_pool(baseline, corners, axes), corners, axes


def test_proposals_cover_elevation_and_near_standoff_without_entering_uld():
    pool, corners, axes = make_pool(Rotation.identity(), np.zeros(3))
    points = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for _, p in pool])
    assert len(pool) == len({name for name, _ in pool}) == 27
    assert sum(name == 'baseline' for name, _ in pool) == 1
    assert np.all((points-corners.mean(axis=0))@axes[0] > 0)
    assert all(len(np.unique(points[:, axis])) == 3 for axis in range(3))
    assert all(p.header.frame_id == 'world' for _, p in pool)


def test_eye_sampling_follows_scene_transform_and_dimensions():
    reference, _, _ = make_pool(Rotation.identity(), np.zeros(3))
    rotation = Rotation.from_euler('xyz', [.4, -.2, 1.1])
    translation = np.array([7., -3., 4.])
    transformed, _, _ = make_pool(rotation, translation, scale=1.7)
    for (name, pose), (other_name, other) in zip(reference, transformed):
        assert name == other_name
        point = np.array([pose.pose.position.x, pose.pose.position.y, pose.pose.position.z])
        actual = [other.pose.position.x, other.pose.position.y, other.pose.position.z]
        np.testing.assert_allclose(actual, rotation.apply(point*1.7)+translation, atol=1e-12)


def test_cheap_visibility_is_an_upper_bound_and_keeps_sensor_geometry():
    inputs = ObservationViewInputs.__new__(ObservationViewInputs)
    inputs.check_budget = lambda: None
    inputs.model = NS(robot=NS(tcp=lambda *a: np.eye(4)))
    inputs.enabled_sensors = ('rgbd',)
    inputs.sensor_paths = {'rgbd': ()}
    inputs.targets = np.array([[0., 0., 1.], [.5, 0., 1.]])
    inputs.corners = np.array([[-1., -1., .5], [1., -1., .5],
                               [1., 1., .5], [-1., 1., .5]])
    inputs.axes = np.array([[0., 0., -1.], [1., 0., 0.], [0., 1., 0.]])
    inputs.intrinsics = NS(k=[100., 0., 100., 0., 100., 100., 0., 0., 1.], width=201, height=201)
    inputs.depth_range = (.1, 5.)
    inputs.boxes = []
    triangles = np.array([[[-.1, -.1, .75], [.1, -.1, .75], [0., .1, .75]]])
    inputs.meshes = [((), np.eye(4), triangles)]
    coarse = inputs.visibility([], include_robot_occlusion=False)
    full = inputs.visibility([])
    assert coarse.tolist() == [True, True]
    assert full.tolist() == [False, True]
    assert np.all(~full | coarse)
