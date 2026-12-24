"""Exercise the aperture-relative proposal through the survey contract."""
from dataclasses import asdict
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_sim_runtime.entry_survey import EntrySurveySettings
from luggage_sim_runtime import entry_view_intent as selector


def sweep(**overrides):
    raw = asdict(EntrySurveySettings(schema='uld_entry_survey_v2',
                                     strict_per_view_evidence=True, max_views=1))
    raw.update(lidar_sweep_views=[[.25, 0., .4]])
    return EntrySurveySettings.from_record({**raw, **overrides})


@pytest.mark.parametrize('bad', [None, True, [[0., 0., .4]], [[.25, .6, .4]], [[.2, 0., 1.]],
                                  [[.25, 0., float('nan')]], [[True, 0., .3]], [[1., 0.]]])
def test_invalid_aperture_proposals(bad):
    with pytest.raises(ValueError, match='LIDAR_SWEEP'):
        sweep(lidar_sweep_views=bad)


def test_requires_fresh_evidence():
    with pytest.raises(ValueError, match='LIDAR_SWEEP'):
        sweep(strict_per_view_evidence=False)


def test_aperture_scaled_pose_and_aim():
    corners = np.array([[5., 1., 2.], [5., 3., 2.], [5., 1., 3.], [5., 3., 3.]])
    pose = NS(pose=NS(position=NS(x=10., y=1., z=1.), orientation=NS()))
    name, target = selector.sweep_proposals(
        pose, corners, np.eye(3), sweep().lidar_sweep_views)[0]
    assert name == 'lidar_sweep_0'
    p, q = target.pose.position, target.pose.orientation
    assert [p.x, p.y, p.z] == pytest.approx([5.5, 2., 2.9])
    direction = corners.mean(0) - [p.x, p.y, p.z]
    aim = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply([0., 0., 1.])
    assert aim == pytest.approx(direction / np.linalg.norm(direction))
    assert pose.pose.position.x == 10.


def test_measured_wall_changes_ranking_but_does_not_fill_unknown(monkeypatch):
    from luggage_sim_runtime.entry_survey import EntryViewContext
    from luggage_description import scene_tf_config_utils as scene_tf
    monkeypatch.setattr(scene_tf, 'load_scene_tf_config', lambda _: {})
    monkeypatch.setattr(scene_tf, 'world_transform', lambda *_: ([3., 0., 0.], [0., 0., 0.]))
    inputs = NS(keys=np.array([[3, 0, 0]]), targets=np.array([[6.5, .5, .5]]),
                sensor_paths={'lidar': ()}, axes=np.eye(3), corners=np.zeros((4, 3)),
                visibility=lambda *a, **kw: np.ones(1, bool), record={})
    monkeypatch.setattr(selector, 'ObservationViewInputs', lambda *a, **kw: inputs)
    monkeypatch.setattr(selector, 'sweep_proposals', lambda *args: [('left', 1.), ('right', 2.)])
    monkeypatch.setattr(selector, 'refine', lambda m, n, s, p: ([p], {}))
    def tcp(hint, path):
        matrix = np.eye(4)
        matrix[:3, 3] = [-5. + 7.*hint[0], .5, .5]
        return matrix
    for wall, expected in [(0, 'left'), (2, 'right')]:
        volume = NS(states=bytes([0, wall, 0, 0, 0]), dimensions_xyz=(5, 1, 1),
                    resolution_m=1., origin_container=(0., 0., 0.), active=(True,)*5)
        context = EntryViewContext(1, NS(volume=volume), frozenset(),
                                   lidar_sweep_views=((.25, 0., .3), (.25, .1, .3)))
        *_, detail = selector.select_entry_intent(
            launch={'observer_inputs': {'integrated_sensors': ['lidar']},
                    'resolved': {'scene_tf_config': 'scene'}},
            context=context, scene=None, model=NS(robot=NS(tcp=tcp)), intrinsics=None,
            joint_names=['j'], measured=NS(name=['j'], position=[0.]), baseline=None,
            deadline=1., clock=lambda: 0., record=lambda _: None)
        assert detail['selected'] == expected
        assert volume.states == bytes([0, wall, 0, 0, 0])


def test_local_surface_option_bound_to_frozen_owner(tmp_path):
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    from luggage_mapping.configuration import owner_configuration
    from luggage_mapping.observer import ObserverConfiguration
    import yaml

    scene = Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    observer = Path(get_package_share_directory('uld_occ_observer'))/'config/observer.yaml'
    digests = []
    for enabled in (False, True):
        owner = owner_configuration(backend='observer', scene=str(scene),
                                    observer_config=observer, artifact_root=tmp_path,
                                    resolution_override='0.02', lidar_local_surface=enabled)
        frozen = yaml.safe_load(Path(owner.observer_config_file).read_bytes())
        assert frozen.get('lidar_local_surface', False) is enabled
        cfg = ObserverConfiguration.load(owner.geometry_file, owner.observer_config_file)
        digests.append(cfg.config_digest)
    assert digests[0] != digests[1]


def path_choice(monkeypatch, *, wall=False, hide_transit=False, grazing=0.,
                collision=False, missing_hint=False):
    from luggage_sim_runtime.entry_survey import EntryViewContext
    from luggage_description import scene_tf_config_utils as scene_tf

    monkeypatch.setattr(scene_tf, 'load_scene_tf_config', lambda _: {})
    monkeypatch.setattr(scene_tf, 'world_transform', lambda *_: ([3., 0., 0.], [0., 0., 0.]))
    keys = np.array([[3, y, 0] for y in range(4)])
    states = np.zeros((1, 4, 5), dtype=np.uint8)
    if wall:
        states[:, :, 1] = 2
    volume = NS(states=states.tobytes(), dimensions_xyz=(5, 4, 1), resolution_m=1.,
                origin_container=(0., 0., 0.), active=(True,)*20)

    def visibility(q, *, include_robot_occlusion=True):
        if 1.2 < q[0] < 1.8:
            return np.array([True, True, True, not (hide_transit and include_robot_occlusion)])
        if q[0] > 1.8:
            return np.array([True, False, False, False])
        return np.array([True, True, True, False])

    def tcp(q, _):
        matrix = np.eye(4)
        matrix[:3, 3] = [2., .5, .5 if wall or 1.2 < q[0] < 1.8 else 5.]
        return matrix

    inputs = NS(keys=keys, targets=keys + [3.5, .5, .5],
                sensor_paths={'lidar': ()}, axes=np.eye(3), corners=np.zeros((4, 3)),
                visibility=visibility, record={},
                scene_box_collision=lambda q: 'fixture' if collision and q[0] == 2. else None)
    monkeypatch.setattr(selector, 'ObservationViewInputs', lambda *a, **kw: inputs)
    monkeypatch.setattr(selector, 'sweep_proposals', lambda *args: [('short', 1.), ('long', 2.)])
    monkeypatch.setattr(selector, 'refine', lambda m, n, s, p: (None if missing_hint and p == 2. else [p], {}))
    context = EntryViewContext(1, NS(volume=volume), frozenset(), min_grazing_deg=grazing,
                              lidar_sweep_views=((.25, 0., .3), (.25, .1, .3)))
    records = []
    result = selector.select_entry_intent(
        launch={'observer_inputs': {'integrated_sensors': ['lidar']},
                'resolved': {'scene_tf_config': 'scene'}},
        context=context, scene=None, model=NS(robot=NS(tcp=tcp)), intrinsics=None,
        joint_names=['j'], measured=NS(name=['j'], position=[0.]), baseline=None,
        deadline=1., clock=lambda: 0., record=records.append)
    assert volume.states == states.tobytes()
    assert all(r['prediction_only'] for r in records)
    return result[-1]


def test_sweep_selects_path_gain_even_when_endpoint_bound_is_lower(monkeypatch):
    detail = path_choice(monkeypatch)
    assert detail['selected'] == 'long'
    assert detail['best_predicted_gain'] == 4


def test_path_union_counts_each_unknown_once(monkeypatch):
    detail = path_choice(monkeypatch)
    rows = {row['name']: row for row in detail['candidates']}
    assert rows['short']['predicted_gain_upper_bound'] == 3
    assert rows['long']['predicted_gain'] == 4
    assert rows['long']['endpoint_predicted_gain'] == 1
    assert rows['long']['path_only_predicted_gain'] == 3


def test_measured_wall_blocks_transit_gain_without_changing_unknown(monkeypatch):
    detail = path_choice(monkeypatch, wall=True)
    assert detail['selected'] == 'short'
    assert detail['best_predicted_gain'] == 0
    assert all(row['predicted_gain'] == 0 for row in detail['candidates'])


@pytest.mark.parametrize('options', [dict(hide_transit=True), dict(grazing=15.),
                                    dict(collision=True), dict(missing_hint=True)])
def test_path_gain_respects_visibility_grazing_and_endpoint_admission(monkeypatch, options):
    assert path_choice(monkeypatch, **options)['selected'] == 'short'


def test_high_lateral_proposal_combines_only_offsets_at_the_same_standoff():
    corners = np.array([[5., y, z] for y in (1., 3.) for z in (2., 3.)])
    pose = NS(pose=NS(position=NS(), orientation=NS()))
    views = ((.2, -.1, .3), (.3, .4, .2), (.2, 0., .4))
    proposals = selector.sweep_proposals(pose, corners, np.eye(3), views)
    assert len(proposals) == 4
    p = proposals[-1][1].pose.position
    assert [p.x, p.y, p.z] == pytest.approx([5.4, 1.8, 2.9])
    for configured in (views[:2], views + ((.2, -.1, .4),), views * 4):
        assert len(selector.sweep_proposals(pose, corners, np.eye(3), configured)) == len(configured)


@pytest.mark.parametrize('collision', [False, True])
def test_high_lateral_view_reaches_shadow_only_when_admitted(monkeypatch, collision):
    from luggage_description import scene_tf_config_utils as scene_tf
    from luggage_sim_runtime.entry_survey import EntryViewContext
    from luggage_planning.geometry.observation_visibility import through_aperture

    monkeypatch.setattr(scene_tf, 'load_scene_tf_config', lambda _: {})
    monkeypatch.setattr(scene_tf, 'world_transform', lambda *_: (np.zeros(3), np.zeros(3)))
    corners = np.array([[0., y, z] for y in (-.5, .5) for z in (0., 1.)])
    keys = np.array([[0, 0, 5], [0, 8, 5]])
    volume = NS(states=bytes(200), active=(True,)*200, dimensions_xyz=(2, 10, 10),
                resolution_m=.1, origin_container=(-.2, 0., 0.))
    targets = volume.origin_container + (keys + .5)*volume.resolution_m

    # Cartesian joints put the LiDAR at the proposed eye. The high central
    # ray clips the jamb and the low lateral ray misses the grazing threshold.
    def tcp(q, path):
        transform = np.eye(4)
        transform[:3, 3] = q
        return transform

    def refine(model, names, measured, pose):
        p = pose.pose.position
        return [p.x, p.y, p.z], {}

    inputs = NS(corners=corners, axes=np.eye(3), targets=targets, keys=keys, record={},
                sensor_paths={'lidar': ()},
                visibility=lambda q, **kw: through_aperture(q, targets, corners, np.eye(3)),
                scene_box_collision=lambda q: 'box' if collision and q[1] < 0 and q[2] > .8 else None)
    monkeypatch.setattr(selector, 'ObservationViewInputs', lambda *a, **kw: inputs)
    monkeypatch.setattr(selector, 'refine', refine)
    context = EntryViewContext(1, NS(volume=volume), frozenset(), min_grazing_deg=15.,
                               lidar_sweep_views=((.25, -.25, .2), (.25, 0., .4)))
    *_, detail = selector.select_entry_intent(
        launch={'observer_inputs': {'integrated_sensors': ['lidar']},
                'resolved': {'scene_tf_config': 'scene'}},
        context=context, scene=None, model=NS(robot=NS(tcp=tcp)), intrinsics=None,
        joint_names=list('xyz'), measured=NS(name=list('xyz'), position=[.75, 0., .7]),
        baseline=NS(pose=NS(position=NS(), orientation=NS())),
        deadline=1., clock=lambda: 0., record=lambda _: None)
    assert detail['best_predicted_gain'] == (1 if collision else 2)
    assert detail['selected'] == ('lidar_sweep_1' if collision else 'lidar_sweep_2')


def test_bounded_surface_requires_compatible_frozen_owner(tmp_path):
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    from luggage_mapping.configuration import owner_configuration
    from luggage_mapping.observer import ObserverConfiguration
    import yaml

    scene = Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    base = Path(get_package_share_directory('uld_occ_observer'))/'config/observer.yaml'
    def owner(**kwargs):
        return owner_configuration(backend='observer', scene=str(scene), observer_config=base,
                                   artifact_root=tmp_path, resolution_override='0.02', **kwargs)
    def digest(files):
        return ObserverConfiguration.load(files.geometry_file, files.observer_config_file).config_digest
    bounded = owner(lidar_ray_policy='bounded_surface')
    assert digest(bounded) != digest(owner())
    assert yaml.safe_load(Path(bounded.observer_config_file).read_bytes())['lidar_ray_policy'] == 'bounded_surface'
    with pytest.raises(ValueError, match='CONFLICTING_LIDAR_SURFACE_POLICIES'):
        owner(lidar_ray_policy='bounded_surface', lidar_local_surface=True)
    with pytest.raises(ValueError, match='INVALID_LIDAR_RAY_POLICY'):
        owner(lidar_ray_policy='unregistered')
