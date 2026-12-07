"""Identity-bound inputs and bounded visibility predictions for startup ranking.

Only the expanded own-robot URDF, public scene boxes, calibrated opening and
already captured O evidence are consumed. No simulator geometry or cargo prior.
Predictions are optimistic: clutter/material/sampling and omitted shapes remain
unknown until measured. Native IK and motion checks retain full safety ownership.
"""
from dataclasses import asdict
import hashlib
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from luggage_description.scene_tf_config_utils import (
    load_scene_tf_config, world_transform, container_opening_aperture_corners_in_container,
    container_opening_axes_in_container, container_inner_geometry_descriptor)
from luggage_description.stl_geometry import stl_arrays_from_bytes
from luggage_mapping.observer import ObserverConfiguration
from luggage_mapping.snapshot import require_surface_volume_binding
from luggage_planning.geometry.observation_visibility import through_aperture, box_blocks, mesh_blocks


# Compute bound, not a coverage or safety threshold. Lattice includes iz=0.
MAX_VIEW_PREDICTION_TARGETS = 1200


def remaining_unknown_sample(states, active, dimensions):
    """Sample the actual remaining unknown set, including thin boundary strips.

    Sampling a domain lattice first can omit every cell of a narrow residual
    shadow. Linear native-key order keeps this bounded sample deterministic;
    the complete leased volume remains the only source of actual coverage.
    """
    flat = np.flatnonzero((states == 0) & active)
    step = max(1, math.ceil(len(flat)/MAX_VIEW_PREDICTION_TARGETS))
    flat = flat[::step]
    nx, ny, _ = dimensions
    return np.column_stack((flat % nx, (flat//nx) % ny, flat//(nx*ny)))
# Mid-360S published envelope; an angular/range prediction, not detection proof.
# https://www.livoxtech.com/mid-360s/specs
LIDAR_ELEVATION_DEG = (-7., 52.)
LIDAR_RANGE_M = (.1, 40.)


class UnsupportedPrediction(ValueError):
    """The optional heuristic cannot model an input; retain baseline explicitly."""


def pose_transform(pose):
    p, q = pose.position, pose.orientation
    values = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w], dtype=float)
    if not np.all(np.isfinite(values)) or np.linalg.norm(values[3:]) == 0:
        raise ValueError('STARTUP_VIEW_INVALID_SCENE_POSE')
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(values[3:]).as_matrix()
    result[:3, 3] = values[:3]
    return result


def collision_origin(collision):
    result = np.eye(4)
    origin = collision.find('origin')
    if origin is not None:
        result[:3, 3] = [float(v) for v in origin.get('xyz', '0 0 0').split()]
        result[:3, :3] = Rotation.from_euler('xyz',
            [float(v) for v in origin.get('rpy', '0 0 0').split()]).as_matrix()
    if not np.all(np.isfinite(result)):
        raise ValueError('STARTUP_VIEW_INVALID_COLLISION_ORIGIN')
    return result


def package_mesh_path(uri):
    from ament_index_python.packages import get_package_share_directory
    if not uri.startswith('package://'):
        raise UnsupportedPrediction('non_package_own_mesh')
    package, separator, relative = uri[len('package://'):].partition('/')
    if not package or not separator or not relative or '..' in Path(relative).parts:
        raise ValueError('STARTUP_VIEW_INVALID_MESH_URI')
    return Path(get_package_share_directory(package))/relative


class ObservationViewInputs:
    """One invocation owns geometry and immutable-map sampling; no global cache."""

    def __init__(self, launch, context, scene, model, intrinsics, check_budget,
                 *, enabled_sensors=('rgbd', 'lidar'), sample_remaining_unknown=False):
        from shape_msgs.msg import SolidPrimitive

        self.check_budget = check_budget
        if (not enabled_sensors or len(set(enabled_sensors)) != len(enabled_sensors)
                or set(enabled_sensors)-{'rgbd', 'lidar'}):
            raise ValueError('OBSERVATION_PREDICTION_SENSORS_INVALID')
        self.enabled_sensors = tuple(enabled_sensors)
        check_budget()
        if scene is None:
            raise ValueError('STARTUP_VIEW_SCENE_REQUIRED')
        snapshot = context.snapshot
        source, volume = snapshot.source, snapshot.volume
        config = ObserverConfiguration.load(**dict(
            geometry_file=launch['map_owner']['geometry_file'],
            config_file=launch['map_owner']['config_file']))
        descriptor = config.descriptor()
        require_surface_volume_binding(snapshot.surface, volume)
        if (source != volume.source or source.producer != 'observer'
                or source.scene_revision != launch['scene_revision']
                or source.geometry_hash != descriptor['geometry_hash']
                or source.config_digest != config.config_digest
                or source.epoch != str(context.epoch) or source.initialization_id
                or source.observed_revision <= 0 or source.last_integrated_stamp_ns <= 0
                or volume.dimensions_xyz != config.dimensions_xyz
                or volume.resolution_m != config.resolution_m
                or volume.origin_container != (-descriptor['length']/2, -descriptor['width']/2, descriptor['floor_z'])):
            raise ValueError('STARTUP_VIEW_SNAPSHOT_IDENTITY_MISMATCH')
        dimensions = volume.dimensions_xyz
        count = math.prod(dimensions)
        if len(volume.states) != count or len(volume.active) != count:
            raise ValueError('STARTUP_VIEW_INCOMPLETE_VOLUME')
        states = np.frombuffer(volume.states, dtype=np.uint8)
        active = np.asarray(volume.active, dtype=bool)
        if np.any(states > 3) or np.any((states == 3) & active):
            raise ValueError('STARTUP_VIEW_INVALID_VOLUME_STATE')
        target_keys = getattr(context, 'target_keys', None)
        stride = 1
        if target_keys is None and sample_remaining_unknown:
            keys = remaining_unknown_sample(states, active, dimensions)
        elif target_keys is None:
            while math.prod(math.ceil(n/stride) for n in dimensions) > MAX_VIEW_PREDICTION_TARGETS:
                stride += 1
            keys = np.array([(x, y, z) for z in range(0, dimensions[2], stride)
                             for y in range(0, dimensions[1], stride)
                             for x in range(0, dimensions[0], stride)], dtype=int)
        else:
            keys = np.asarray(target_keys, dtype=int)
            if (keys.ndim != 2 or keys.shape[1] != 3 or not 0 < len(keys) <= 65536
                    or np.any(keys < 0) or np.any(keys >= np.asarray(dimensions))):
                raise ValueError('INVALID_TARGET_OBSERVATION_KEYS')
            # Deterministic bounded prediction sample; actual gain checks the
            # complete requested ROI rather than this optimistic view sample.
            step = max(1, math.ceil(len(keys)/MAX_VIEW_PREDICTION_TARGETS))
            keys = keys[::step]
        flat = keys[:, 0]+dimensions[0]*(keys[:, 1]+dimensions[1]*keys[:, 2])
        unknown = (states[flat] == 0) & active[flat]
        self.keys = keys[unknown]
        self.floor = self.keys[:, 2] == 0
        scene_config = load_scene_tf_config(launch['resolved']['scene_tf_config'])
        if container_inner_geometry_descriptor(scene_config) != descriptor:
            raise ValueError('STARTUP_VIEW_SCENE_GEOMETRY_MISMATCH')
        xyz, rpy = world_transform(scene_config, 'container_link')
        rotation = Rotation.from_euler('xyz', rpy)
        self.corners = rotation.apply(container_opening_aperture_corners_in_container(scene_config))+xyz
        self.axes = rotation.apply(container_opening_axes_in_container(scene_config))
        centers = np.array(volume.origin_container)+(self.keys+.5)*volume.resolution_m
        self.targets = rotation.apply(centers)+xyz
        self.intrinsics = intrinsics
        k = np.asarray(intrinsics.k)
        distortion = np.asarray(intrinsics.d)
        if (k.shape != (9,) or not np.all(np.isfinite(k)) or k[0] <= 0 or k[4] <= 0
                or not np.all(np.isfinite(distortion))
                or intrinsics.width <= 1 or intrinsics.height <= 1
                or intrinsics.header.frame_id != 'camera_depth_optical_frame'):
            raise ValueError('STARTUP_VIEW_INVALID_INTRINSICS')
        # Finite distortion is unsupported by this optional prediction. Broken
        # calibration is a refusal, never a compatibility fallback into motion.
        if np.any(distortion != 0) or np.any(k[[1,3,6,7]] != 0) or k[8] != 1:
            raise UnsupportedPrediction('non_pinhole_optical_model')
        observer_path = Path(launch['map_owner']['config_file'])
        observer = yaml.safe_load(observer_path.read_bytes())
        self.depth_range = (float(observer['depth_z_min_m']), float(observer['depth_z_max_m']))
        if not 0 < self.depth_range[0] < self.depth_range[1] < math.inf:
            raise ValueError('STARTUP_VIEW_INVALID_DEPTH_RANGE')
        self.model = model
        self.sensor_paths = dict(rgbd=model.camera_path, lidar=model.robot.path_to('livox_frame'))
        if not self.sensor_paths['lidar']:
            raise UnsupportedPrediction('no_lidar_frame')
        self.omissions, self.boxes, self.box_records, self.meshes, self.collision_samples = [], [], [], [], []
        identities = {}
        for obj in scene.world.collision_objects:
            check_budget()
            if obj.header.frame_id != 'world':
                raise UnsupportedPrediction('scene_object_not_world:'+obj.id)
            if len(obj.primitives) != len(obj.primitive_poses):
                raise ValueError('STARTUP_VIEW_SCENE_SHAPE_POSES_MISMATCH')
            for primitive, pose in zip(obj.primitives, obj.primitive_poses):
                if primitive.type != SolidPrimitive.BOX:
                    self.omissions.append(dict(object_id=obj.id, kind='non_box_primitive'))
                    continue
                half = np.asarray(primitive.dimensions, dtype=float)/2
                if half.shape != (3,) or not np.all(np.isfinite(half)) or np.any(half <= 0):
                    raise ValueError('STARTUP_VIEW_INVALID_SCENE_BOX')
                box_tf = pose_transform(obj.pose)@pose_transform(pose)
                self.boxes.append((box_tf, half))
                self.box_records.append((obj.id, box_tf, half))
            if obj.meshes or obj.planes:
                self.omissions.append(dict(object_id=obj.id, kind='public_mesh_or_plane',
                    handling='calibrated_portal_only_for_container; not_physics_mesh'))
        static_base_links = {'world', 'world_base', 'elfin_base_link', 'elfin_base', 'elfin_link1'}
        for link in model.robot.root.findall('link'):
            link_name = link.get('name')
            link_path = model.robot.path_to(link_name)
            for index, collision in enumerate(link.findall('collision')):
                check_budget()
                local_tf = collision_origin(collision)
                mesh = collision.find('geometry/mesh')
                if mesh is None:
                    box = collision.find('geometry/box')
                    if box is not None and link_name not in static_base_links:
                        size = np.array([float(v) for v in box.get('size', '').split()])
                        if size.shape == (3,) and np.all(np.isfinite(size)) and np.all(size > 0):
                            half = size / 2.
                            corners = np.array([[x, y, z] for x in (-half[0], half[0])
                                                for y in (-half[1], half[1])
                                                for z in (-half[2], half[2])], dtype=float)
                            self.collision_samples.append((link_name, link_path, local_tf, corners))
                    self.omissions.append(dict(link=link_name, collision=index,
                        kind='own_primitive_including_sensor_housings', native_checked=True))
                    continue
                path = package_mesh_path(mesh.get('filename', ''))
                data = path.read_bytes()
                identities[str(path)] = hashlib.sha256(data).hexdigest()
                vertices, faces = stl_arrays_from_bytes(data, str(path))
                scale = np.array([float(v) for v in mesh.get('scale', '1 1 1').split()])
                if scale.shape != (3,) or not np.all(np.isfinite(scale)) or np.any(scale <= 0):
                    raise ValueError('STARTUP_VIEW_INVALID_MESH_SCALE')
                scaled = vertices*scale
                triangles = scaled[faces]
                if not len(triangles) or not np.all(np.isfinite(triangles)):
                    raise ValueError('STARTUP_VIEW_INVALID_OWN_MESH')
                self.meshes.append((link_path, local_tf, triangles))
                if link_name not in static_base_links and len(scaled):
                    stride_v = max(1, len(scaled)//64)
                    self.collision_samples.append((link_name, link_path, local_tf, scaled[::stride_v]))
        self.record = dict(source=asdict(source), target_roi=target_keys is not None, stride=stride, maximum_targets=MAX_VIEW_PREDICTION_TARGETS,
            sampling='remaining_unknown' if sample_remaining_unknown and target_keys is None else 'domain_or_roi',
            enabled_sensors=list(self.enabled_sensors),
            keys=self.keys.tolist(), floor_unknown_denominator=int(self.floor.sum()),
            volume_unknown_denominator=len(self.keys), mesh_identities=identities,
            omissions=self.omissions, model_sha256=model.model_sha256,
            aperture_corners_world=self.corners.tolist(), aperture_axes_world=self.axes.tolist(),
            depth_range_m=list(self.depth_range), lidar_elevation_deg=list(LIDAR_ELEVATION_DEG),
            lidar_range_m=list(LIDAR_RANGE_M),
            prediction_only=True, physical_visibility='not_evaluated')

    def visibility(self, joints, *, include_robot_occlusion=True):
        """Pointwise optical/LiDAR prediction; omitting own meshes is an upper bound.

        The inexpensive bound retains the same sensor FK, aperture, FOV and
        public boxes. Full prediction only subtracts own-mesh occlusion, so a
        caller may prune a bound that cannot beat its best fully scored view.
        Neither mode grants motion or updates sensor evidence.
        """
        world_meshes = []
        for path, local, triangles in self.meshes if include_robot_occlusion else ():
            self.check_budget()
            transform = self.model.robot.tcp(joints, path)@local
            world_meshes.append(triangles@transform[:3, :3].T+transform[:3, 3])
        masks = []
        for sensor in self.enabled_sensors:
            path = self.sensor_paths[sensor]
            self.check_budget()
            transform = self.model.robot.tcp(joints, path)
            eye = transform[:3, 3]
            local = (self.targets-eye)@transform[:3, :3]
            if sensor == 'rgbd':
                k, z = self.intrinsics.k, local[:, 2]
                u = np.divide(k[0]*local[:, 0], z, out=np.zeros(len(z)), where=z > 0)+k[2]
                v = np.divide(k[4]*local[:, 1], z, out=np.zeros(len(z)), where=z > 0)+k[5]
                eligible = ((z >= self.depth_range[0]) & (z <= self.depth_range[1])
                    & (u >= 0) & (u <= self.intrinsics.width-1)
                    & (v >= 0) & (v <= self.intrinsics.height-1))
            else:
                distance = np.linalg.norm(local, axis=1)
                angle = np.rad2deg(np.arctan2(local[:, 2], np.linalg.norm(local[:, :2], axis=1)))
                eligible = ((angle >= LIDAR_ELEVATION_DEG[0]) & (angle <= LIDAR_ELEVATION_DEG[1])
                    & (distance >= LIDAR_RANGE_M[0]) & (distance <= LIDAR_RANGE_M[1]))
            eligible &= through_aperture(eye, self.targets, self.corners, self.axes)
            for transform, half in self.boxes:
                eligible &= ~box_blocks(eye, self.targets, transform, half)
            for triangles in world_meshes:
                self.check_budget()
                indices = np.flatnonzero(eligible)
                if not len(indices):
                    break
                eligible[indices] &= ~mesh_blocks(eye, self.targets[indices], triangles,
                                                   check_budget=self.check_budget)
            masks.append(eligible)
        return np.logical_or.reduce(masks)

    def scene_box_collision(self, joints, *, margin_m=0.002):
        """Heuristic pre-screen against public scene boxes; never motion authority.

        Catches obvious pedestal/platform collisions on refined IK hints so entry
        ranking does not waste a bounded view attempt on an immediate native IK
        refusal. Native MoveIt IK and guarded MoveGroup retain sole safety ownership.
        """
        if not self.box_records or not self.collision_samples:
            return None
        for link_name, path, local_tf, points in self.collision_samples:
            self.check_budget()
            transform = self.model.robot.tcp(joints, path)@local_tf
            world_points = points@transform[:3, :3].T + transform[:3, 3]
            for box_id, box_tf, half in self.box_records:
                local = (world_points - box_tf[:3, 3])@box_tf[:3, :3]
                if np.any(np.all(np.abs(local) <= half + margin_m, axis=1)):
                    return f'{link_name}->{box_id}'
        return None
