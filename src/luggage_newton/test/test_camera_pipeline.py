import os
from pathlib import Path

import numpy as np
import pytest
import yaml

from luggage_newton.camera import images, exposure
from luggage_newton.camera_pipeline import camera_command, open_camera


@pytest.mark.parametrize('dt', [5000000, 10000000])
def test_exposure_boundaries(dt):
    stamps = [i for i in range(dt, 10**10+1, dt) if exposure(i, dt)]
    assert len(stamps) == 150
    assert all(0 <= stamp*15 - i*10**9 < dt*15 for i, stamp in enumerate(stamps, 1))


def test_aligned_encoding():
    rgb = np.zeros((360, 640, 3), np.uint8)
    depth = np.ones(rgb.shape[:2], np.float32)
    depth[0, :2] = [np.inf, 0.26]
    k = np.array([[323., 0., 319.5], [0., 323., 179.5], [0., 0., 1.]])
    info, color, metres, mm = images(1000000003, rgb, depth, k)
    assert color.header == metres.header == mm.header == info.header
    assert info.header.stamp.sec == 1 and info.header.stamp.nanosec == 3
    assert np.frombuffer(mm.data, '<u2')[:3].tolist() == [0, 260, 1000]
    assert info.k.tolist() == k.flatten().tolist()
    with pytest.raises(ValueError):
        images(1, rgb, depth, k*0)
    with pytest.raises(ValueError):
        images(1, rgb, depth.astype(float), k)


def test_no_launch_for_bad_arrival(tmp_path):
    with pytest.raises(ValueError):
        with open_camera(tmp_path, tmp_path, dict(model_name="test", generation=0)):
            pytest.fail()


@pytest.mark.skipif('LUGGAGE_SEMANTIC_PYDEPS' not in os.environ, reason='requires frozen YOLO')
def test_production_command(tmp_path):
    from ament_index_python.packages import get_package_share_directory
    scene = Path(get_package_share_directory('luggage_description')) / 'config/scene_tf_deploy_update.yaml'
    from luggage_newton.operation import resolved_configuration
    config = resolved_configuration(Path(__file__).resolve().parents[3] /
        'scripts/production/config/observed_cpp_vertical.yaml', tmp_path)
    cmd, env, pins = camera_command(tmp_path, config)
    params = yaml.safe_load(Path(cmd[-1]).read_text())['/**']['ros__parameters']
    assert params['reliable_color_output'] is True
    assert params['model_name'] in pins and params['require_backend'] == 'bbox_fill'
    assert params['pickup_mode'] == 'event' and params['top_surface_mode'] == 'dynamic'
    assert params['camera_info_shared'] is False and not params['eval_declared_size']
    from luggage_sim_runtime.operation_launch import operation_evidence_lifetime_s
    assert params['frozen_suction_lifetime_s'] == pytest.approx(operation_evidence_lifetime_s(config))
    assert env['PYTHONNOUSERSITE'] == '1' and '--mirror' in cmd


def test_explicit_offline_prefix_is_pinned_and_supplies_gpu_libraries(monkeypatch, tmp_path):
    from luggage_newton.inputs import digest
    from luggage_newton.operation import resolved_configuration
    config = resolved_configuration(Path(__file__).resolve().parents[3] /
        'scripts/production/config/observed_cpp_vertical.yaml', tmp_path)
    deps = tmp_path/'pydeps-frozen'
    library = deps/'nvidia/cublas/lib'
    library.mkdir(parents=True)
    monkeypatch.setenv('LUGGAGE_SEMANTIC_PYDEPS', str(deps))
    with pytest.raises(FileNotFoundError, match='DEPLOYED.json'):
        camera_command(tmp_path, config)
    receipt = deps/'DEPLOYED.json'
    receipt.write_text('{}')
    _, env, pins = camera_command(tmp_path, config)
    assert pins[str(receipt)] == digest(receipt)
    assert env['PYTHONPATH'].split(os.pathsep)[0] == str(deps)
    assert env['LD_LIBRARY_PATH'].split(os.pathsep)[0] == str(library)
