import numpy as np
import pytest

from research.newton_scene.settle import analyze


@pytest.fixture
def trace():
    n = 12000
    states = dict(time_s=np.arange(n+1)*.01, pose=np.tile([0, 0, .655, 0, 0, 0, 1.], (n+1, 1)),
                  contact_count=np.ones(n, dtype=int), velocity=np.zeros((n+1, 6)))
    contacts = dict(step=np.arange(n), normal=np.tile([0., 0, -1], (n, 1)),
                    force_N=np.tile([0., 0, 78.4], (n, 1)), torque_Nm=np.zeros((n, 3)),
                    shapes=np.tile([0, 2], (n, 1)), points_m=np.zeros((n, 2, 3)), depth_m=np.zeros(n))
    return states, contacts


def test_single_missing_or_bad_step(trace):
    states, contacts = trace
    n = len(contacts['step'])
    assert analyze(states, contacts, .01, 2)['passed']
    states['pose'][-1, 3] = .1
    contacts['torque_Nm'][700, 0] = .0011
    contacts['force_N'][440, 2] *= -1
    contacts['normal'][440, 2] = 1
    report = analyze(states, contacts, .01, 2)
    assert not report['passed']
    assert report['angular_violations'] == 1
    assert report['start_inertia_residual_Nm'] == pytest.approx(.0011)
    assert report['peak_reverse_N'] == pytest.approx(78.4)
    assert report['first_failure_step'] == dict(tilt=n, angular_balance=700, reverse_support=440)
    states['contact_count'][-1] = 0
    with pytest.raises(ValueError):
        analyze(states, contacts, .01, 2)


def test_frame_reaction_is_not_floor_support(trace):
    states, contacts = trace
    contacts['shapes'][:, 1] = 1
    report = analyze(states, contacts, .01, 2)
    assert not report['passed']
    assert report['mean_floor_z_N'] == 0
    assert report['mean_frame_z_N'] == pytest.approx(78.4)


def test_wrong_mesh_or_missing_panel_is_refused():
    from research.newton_scene.settle import check_manifest

    cargo = 'suitcase_loafbrr_small.stl'
    parts = [f'cad_{i:03}.stl' for i in range(61)]
    files = {p: p for p in [cargo, *parts]}
    info = dict(cargo=cargo, uld=parts, sha256=files.copy())
    info['sha256'][cargo] = 'different'
    with pytest.raises(ValueError, match='assets'):
        check_manifest(info, files)
    info.update(sha256=files, uld=parts[:-1])
    with pytest.raises(ValueError, match='assets'):
        check_manifest(info, files)
