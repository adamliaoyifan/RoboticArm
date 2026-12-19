"""Pin one effective map-owner configuration for all integrated consumers."""
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path

import yaml

from luggage_description.cargo_grid_parameters import resolve_resolution
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_mapping.observer import ObserverConfiguration


@dataclass(frozen=True)
class MapOwnerConfiguration:
    backend: str
    resolution_m: float
    geometry_file: str = ''
    observer_config_file: str = ''


def _write_immutable(path, content):
    try:
        with path.open('xb') as stream:
            stream.write(content)
    except FileExistsError:
        if path.read_bytes() != content:
            raise ValueError('MAP_OWNER_ARTIFACT_CONTENT_MISMATCH')


def owner_configuration(*, backend, scene, resolution_override='',
                        observer_config='', artifact_root=None, lidar_local_surface=False,
                        lidar_ray_policy=None):
    if backend not in ('observer', 'grid_g'):
        raise ValueError('occupancy_backend must be observer or grid_g')
    resolution = resolve_resolution(resolution_override)
    if lidar_ray_policy is not None and backend != 'observer':
        raise ValueError('RAY_POLICY_REQUIRES_OBSERVER')
    if backend == 'grid_g':
        return MapOwnerConfiguration(backend, resolution)
    descriptor = descriptor_from_scene_config(load_scene_tf_config(scene)).descriptor()
    canonical = json.dumps(descriptor, sort_keys=True, separators=(',', ':'), allow_nan=False)
    geometry = yaml.safe_dump(dict(schema='uld_geometry_export_v1', descriptor_json=canonical,
        descriptor_sha256=hashlib.sha256(canonical.encode()).hexdigest()), sort_keys=True).encode()
    configuration = yaml.safe_load(Path(observer_config).read_bytes())
    configuration['resolution_m'] = resolution
    if lidar_local_surface:
        configuration['lidar_local_surface'] = True
    if lidar_ray_policy is not None:
        configuration['lidar_ray_policy'] = lidar_ray_policy
    encoded = yaml.safe_dump(configuration, sort_keys=True).encode()
    identity = hashlib.sha256(geometry+b'\n'+encoded).hexdigest()
    root = (Path(artifact_root) if artifact_root is not None else
            Path(os.environ.get('ROS_HOME', Path.home()/'.ros'))/'luggage_mapping')
    folder = root/identity
    folder.mkdir(parents=True, exist_ok=True)
    geometry_path, config_path = folder/'geometry.yaml', folder/'observer.yaml'
    _write_immutable(geometry_path, geometry)
    _write_immutable(config_path, encoded)
    # Validate the very bytes both the native owner and readers will consume.
    admitted = ObserverConfiguration.load(geometry_path, config_path)
    if admitted.resolution_m != resolution:
        raise ValueError('MAP_OWNER_RESOLUTION_MISMATCH')
    return MapOwnerConfiguration(backend, resolution, str(geometry_path), str(config_path))


def lidar_dependencies(owner, urdf, profile=None, *, self_mask=None):
    """Fingerprint the physical Livox chain and its admission path, excluding D555 corrections."""
    from luggage_description.deploy_manifest import fixed_link_transform
    from luggage_description.runtime_profile import canonical_hash, sha256_file
    from luggage_description.sensor_extrinsics import EOF, LIDAR
    from luggage_mapping.composition import self_mask_node_kwargs

    if owner.backend != 'observer':
        raise ValueError('PRESCAN_REQUIRES_OBSERVER')
    config = ObserverConfiguration.load(owner.geometry_file, owner.observer_config_file)
    calibration = hashlib.sha256(urdf.encode()).hexdigest()
    pose = fixed_link_transform(urdf, EOF, LIDAR)
    if profile is not None:
        import numpy as np
        from scipy.spatial.transform import Rotation

        physical = np.eye(4)
        physical[:3, :3] = Rotation.from_quat(pose['quaternion_xyzw']).as_matrix()
        physical[:3, 3] = pose['translation']
        if not np.allclose(profile.transform('lidar'), physical, rtol=0, atol=1e-12):
            raise ValueError('LIDAR_EXTRINSICS_CHANGED_REBUILD_FROM_SCANS')
        if profile.model_sha256 != calibration:
            raise ValueError('SENSOR_MOUNT_MODEL_MISMATCH')

    geometry = config.descriptor()['geometry_hash']
    if self_mask is None:
        self_mask = self_mask_node_kwargs(use_sim_time=False, robot_description=urdf,
            robot_description_semantic='', structure_geometry_hash=geometry)['parameters'][0]
    mask = dict(self_mask)
    if (mask.pop('robot_description') != urdf or mask['lidar_frame'] != LIDAR
            or mask['structure_geometry_hash'] != geometry or not mask['direct_lidar_admission']):
        raise ValueError('LIDAR_SELF_MASK_MISMATCH')
    mask.pop('robot_description_semantic')  # Bound separately by the combined model digest.
    path = mask.pop('structure_calibration_file')
    if bool(path) != bool(mask['structure_sensor_mount_id']):
        raise ValueError('STRUCTURE_MOUNT_MISMATCH')
    mask['structure_calibration_sha256'] = sha256_file(path) if path else ''
    return dict(parent_frame=EOF, frame_id=LIDAR, xyz_m=pose['translation'],
                quaternion_xyzw=pose['quaternion_xyzw'], calibration_sha256=calibration,
                geometry_hash=geometry, config_digest=config.config_digest,
                geometry_sha256=sha256_file(owner.geometry_file),
                observer_sha256=sha256_file(owner.observer_config_file),
                self_mask_sha256=canonical_hash(mask))
