"""Locate installed description configuration."""

import os

ENV_SCENE_TF = "LUGGAGE_SCENE_TF_CONFIG"


def description_config_path(*parts):
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(get_package_share_directory("luggage_description"), "config", *parts)
