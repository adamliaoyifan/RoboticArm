"""Generated production paths, independent of planning module ownership.

Historical frozen installations remain at their recorded paths. New builds use
the standard colcon build/install/log directories; never auto-select a
historical task-named overlay merely because it exists.
"""
from pathlib import Path
import argparse


RETIRED_SIM_PACKAGES = (
    'luggage_gazebo', 'gz_ros2_control', 'ignition_rendering_vendor', 'ignition_sensors_vendor',
)
RETIRED_SIM_LIBRARIES = (
    'libign_ros2_control-system', 'libgz_ros2_control-system', 'libgz_hardware_plugins',
    'libignition-sensors6-gpu_lidar', 'libignition-rendering6',
    'libignition-rendering6-ogre', 'libignition-rendering-ogre',
)
RETIRED_SIM_RESOURCES = (
    'elfin_control/config/elfin_controllers_sim.yaml',
    'luggage_planning/config/atlas_runtime_gazebo_operation.yaml',
    'luggage_planning/data/reachability_atlas_deploy_update_gazebo',
)


def retired_install_entries(prefix: Path) -> list[str]:
    directories = (
        'share', 'share/colcon-core/packages',
        'share/ament_index/resource_index/packages',
        'lib/python*/site-packages', 'lib/python*/dist-packages',
        'local/lib/python*/site-packages', 'local/lib/python*/dist-packages',
    )
    parents = {prefix}
    libraries = set()
    for root in ('', '*/'):
        for directory in directories:
            parents.update(prefix.glob(root + directory))
        for directory in ('lib', 'opt/ignition-rendering6/lib'):
            libraries.update(prefix.glob(root + directory))
    parents.update(libraries)
    stale = []
    for parent in parents:
        if parent.name == 'share':
            for relative in RETIRED_SIM_RESOURCES:
                entry = parent / relative
                if entry.exists() or entry.is_symlink():
                    stale.append(str(entry.relative_to(prefix)))
        for name in RETIRED_SIM_PACKAGES:
            entry = parent/name
            if entry.exists() or entry.is_symlink():
                stale.append(str(entry.relative_to(prefix)))
    for directory in libraries:
        for parent in (directory, directory / 'ign-rendering-6/engine-plugins'):
            for path in parent.glob('*.so*'):
                name, _, version = path.name.partition('.so')
                if name in RETIRED_SIM_LIBRARIES and (not version or version.startswith('.')):
                    stale.append(str(path.relative_to(prefix)))
    return sorted(stale)


def production_path(workspace: Path, kind: str) -> Path:
    if kind not in ("build", "install", "log"):
        raise ValueError(f"unknown production artifact kind: {kind}")
    return Path(workspace) / kind


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("build", "install", "log"))
    parser.add_argument("--workspace", type=Path,
                        default=Path(__file__).resolve().parents[2])
    args = parser.parse_args()
    path = production_path(args.workspace, args.kind)
    if args.kind == "install" and (retired := retired_install_entries(path)):
        parser.error(f"Retired simulation packages in {path}: {', '.join(retired)}. Use a clean install prefix.")
    print(path)


if __name__ == "__main__":
    main()
