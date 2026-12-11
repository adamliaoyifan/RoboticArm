from elfin_trajectory_executor import site_config_paths as paths
import importlib.util
from pathlib import Path
import pytest


def test_explicit_then_installed_then_relocated_source(monkeypatch, tmp_path):
    share = tmp_path / 'installed'
    source = tmp_path / 'relocated'
    explicit = tmp_path / 'explicit.yaml'
    installed = share / 'config/scene_tf.yaml'
    development = source / 'src/luggage_description/config/scene_tf.yaml'
    for path in (explicit, installed, development):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('fixture')
    monkeypatch.setattr(paths, '_description_share', lambda: share)
    monkeypatch.setattr(paths, '_source_root', lambda: source)
    monkeypatch.setenv('SCENE_TF_CONFIG', str(explicit))
    assert paths.default_scene_tf() == str(explicit)
    explicit.unlink()
    assert paths.default_scene_tf() == str(installed)
    installed.unlink()
    assert paths.default_scene_tf() == str(development)


def test_mid360_prefix_precedes_share_and_source(monkeypatch, tmp_path):
    workspace = tmp_path / 'deployment'
    configured = workspace / 'config/MID360s_config.json'
    configured.parent.mkdir(parents=True)
    configured.write_text('{}')
    monkeypatch.delenv('MID360_CONFIG', raising=False)
    monkeypatch.setenv('COLCON_PREFIX_PATH', str(workspace / 'install'))
    monkeypatch.setattr(paths, '_description_share', lambda: None)
    monkeypatch.setattr(paths, '_source_root', lambda: None)
    assert paths.default_mid360() == str(configured)
    configured.unlink()
    assert paths.default_mid360() == ''


@pytest.mark.parametrize('filename', ['record_site.launch.py', 'overlay_livox_d555.launch.py'])
def test_launch_entries_resolve_explicit_configs(filename, monkeypatch, tmp_path):
    config = tmp_path / 'config'
    config.write_text('fixture')
    monkeypatch.setenv('MID360_CONFIG', str(config))
    monkeypatch.setenv('SCENE_TF_CONFIG', str(config))
    monkeypatch.setattr(paths, '_description_share', lambda: None)
    monkeypatch.setattr(paths, '_source_root', lambda: None)
    source = Path(__file__).resolve().parents[1] / 'launch' / filename
    spec = importlib.util.spec_from_file_location('site_launch_fixture', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module._default_mid360() == str(config)
    assert module._default_scene_tf() == str(config)
