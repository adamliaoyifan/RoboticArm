"""Exercise the aperture-relative proposal through the survey contract."""
from dataclasses import asdict
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_gazebo.entry_survey import EntrySurveySettings
from luggage_gazebo import entry_view_intent as selector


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
    from luggage_gazebo.entry_survey import EntryViewContext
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
        matrix[:3, 3] = [2. if hint[0] == 1. else 9., .5, .5]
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
