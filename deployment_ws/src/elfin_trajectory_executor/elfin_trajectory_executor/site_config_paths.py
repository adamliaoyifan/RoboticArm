"""Shared site config lookup: explicit environment, installed share, source tree.

Source-tree discovery is relative to this module, so relocated development
checkouts do not depend on a particular user's home directory.
"""
import os
from pathlib import Path


def _description_share():
    from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
    try:
        return Path(get_package_share_directory('luggage_description'))
    except PackageNotFoundError:
        return None


def _source_root():
    for parent in Path(__file__).resolve().parents:
        if (parent / 'src/luggage_description').is_dir():
            return parent
    return None


def _first_existing(paths):
    return next((str(path) for path in paths if path and Path(path).is_file()),
                str(paths[0]) if paths else '')


def default_mid360():
    candidates = [os.environ.get('MID360_CONFIG', '')]
    for prefix in os.environ.get('COLCON_PREFIX_PATH', '').split(os.pathsep):
        if prefix:
            candidates.append(Path(prefix).parent / 'config/MID360s_config.json')
    share = _description_share()
    if share is not None:
        candidates.append(share / 'config/MID360s_config.json.example')
    root = _source_root()
    if root is not None:
        candidates.append(root / 'deployment_ws/config/MID360s_config.json')
    return _first_existing(candidates)


def default_scene_tf():
    candidates = [os.environ.get('SCENE_TF_CONFIG', '')]
    share = _description_share()
    if share is not None:
        candidates.extend(share / 'config' / name for name in ('scene_tf.yaml', 'scene_tf.yaml.example'))
    root = _source_root()
    if root is not None:
        candidates.append(root / 'src/luggage_description/config/scene_tf.yaml')
    return _first_existing(candidates)
