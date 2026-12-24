"""Pin one effective map-owner configuration for all integrated consumers."""
from dataclasses import asdict, dataclass
import hashlib
import json
import math
import os
from pathlib import Path

import yaml

from luggage_description.cargo_grid_parameters import resolve_resolution
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.scene_tf_config_utils import load_scene_tf_config


@dataclass(frozen=True)
class ElevationConfig:
    enabled: bool = False
    history_scans: int = 16
    step_reset_m: float = .05
    max_age_ms: int = 1000
    consistency_band_m: float = .01

    @classmethod
    def parse(cls, fields):
        if type(fields) is not dict or set(fields) - cls.__dataclass_fields__.keys():
            raise ValueError('INVALID_ELEVATION_STATS')
        result = cls(**fields)
        if (type(result.enabled) is not bool
                or any(type(n) is not int or not 0 < n < 2**32
                       for n in (result.history_scans, result.max_age_ms))
                or any(type(x) not in (float, int) or not math.isfinite(x)
                       for x in (result.step_reset_m, result.consistency_band_m))
                or result.step_reset_m <= 0 or result.consistency_band_m < 0):
            raise ValueError('INVALID_ELEVATION_STATS')
        return result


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


def _stage_structure(config, base, model, descriptor, resolution):
    """Resolve relative paths before relocating the immutable owner configuration."""
    from luggage_description.container_structure import canonical_json, project_structure

    if ('structure_file' in config) != ('structure_sha256' in config):
        raise ValueError('STRUCTURE_FILE_AND_HASH_REQUIRED')
    if model is not None:
        if 'structure_file' in config:
            raise ValueError('CONFLICTING_STRUCTURE_SOURCES')
        projection = project_structure(model, descriptor, resolution)
        content = canonical_json(projection).encode()+b'\n'
        config['structure_sha256'] = hashlib.sha256(content).hexdigest()
    elif 'structure_file' in config:
        name = config['structure_file']
        if not isinstance(name, str) or not name.strip():
            raise ValueError('STRUCTURE_FILE_UNAVAILABLE')
        content = (base/name).read_bytes()
        if hashlib.sha256(content).hexdigest() != config['structure_sha256']:
            raise ValueError('STRUCTURE_ARTIFACT_CORRUPT')
        projection = json.loads(content)
    else:
        return None
    if not isinstance(projection.get('cells'), list) or not projection['cells']:
        raise ValueError('EMPTY_STRUCTURE_GRID')
    if (projection.get('geometry_hash') != descriptor['geometry_hash']
            or projection.get('resolution_m') != resolution):
        raise ValueError('STRUCTURE_IDENTITY_MISMATCH')
    config['structure_file'] = 'structure.json'
    return content


def owner_configuration(*, backend, scene, resolution_override='',
                        observer_config='', artifact_root=None, structure_model=None,
                        lidar_local_surface=None,
                        lidar_ray_policy=None, lidar_floor_range_error_m=None, elevation_stats=None):
    if elevation_stats is not None:
        if backend != 'observer':
            raise ValueError('ELEVATION_STATS_REQUIRES_OBSERVER')
        if isinstance(elevation_stats, ElevationConfig):
            elevation_stats = asdict(elevation_stats)
        elevation_stats = ElevationConfig.parse(elevation_stats)
    if backend not in ('observer', 'grid_g'):
        raise ValueError('occupancy_backend must be observer or grid_g')
    resolution = resolve_resolution(resolution_override)
    if lidar_ray_policy is not None and backend != 'observer':
        raise ValueError('RAY_POLICY_REQUIRES_OBSERVER')
    if lidar_floor_range_error_m is not None and backend != 'observer':
        raise ValueError('FLOOR_RETURN_REQUIRES_OBSERVER')
    if backend == 'grid_g':
        if structure_model is not None:
            raise ValueError('STRUCTURE_REQUIRES_OBSERVER')
        return MapOwnerConfiguration(backend, resolution)
    descriptor = descriptor_from_scene_config(load_scene_tf_config(scene)).descriptor()
    canonical = json.dumps(descriptor, sort_keys=True, separators=(',', ':'), allow_nan=False)
    geometry = yaml.safe_dump(dict(schema='uld_geometry_export_v1', descriptor_json=canonical,
        descriptor_sha256=hashlib.sha256(canonical.encode()).hexdigest()), sort_keys=True).encode()
    configuration = yaml.safe_load(Path(observer_config).read_bytes())
    configuration['resolution_m'] = resolution
    # None inherits the input. Keep an implicit false absent to preserve stock digests.
    if lidar_local_surface is False and 'lidar_local_surface' not in configuration:
        lidar_local_surface = None
    if lidar_local_surface is not None:
        configuration['lidar_local_surface'] = lidar_local_surface
    if lidar_ray_policy is not None:
        configuration['lidar_ray_policy'] = lidar_ray_policy
    if lidar_floor_range_error_m is not None:
        configuration['lidar_floor_range_error_m'] = lidar_floor_range_error_m
    if elevation_stats is not None:
        configuration['elevation_stats'] = asdict(elevation_stats)
    structure = _stage_structure(configuration, Path(observer_config).parent, structure_model,
                                 descriptor, resolution)
    encoded = yaml.safe_dump(configuration, sort_keys=True).encode()
    identity = hashlib.sha256(geometry+b'\n'+encoded).hexdigest()
    root = (Path(artifact_root) if artifact_root is not None else
            Path(os.environ.get('ROS_HOME', Path.home()/'.ros'))/'luggage_mapping')
    folder = root/identity
    folder.mkdir(parents=True, exist_ok=True)
    geometry_path, config_path = folder/'geometry.yaml', folder/'observer.yaml'
    _write_immutable(geometry_path, geometry)
    if structure is not None:
        _write_immutable(folder/configuration['structure_file'], structure)
    _write_immutable(config_path, encoded)
    # Validate the very bytes both the native owner and readers will consume.
    from luggage_mapping.observer import ObserverConfiguration
    admitted = ObserverConfiguration.load(geometry_path, config_path)
    if admitted.resolution_m != resolution:
        raise ValueError('MAP_OWNER_RESOLUTION_MISMATCH')
    return MapOwnerConfiguration(backend, resolution, str(geometry_path), str(config_path))
