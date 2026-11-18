#!/usr/bin/env python3
"""Runtime spawner for the single fixed-source pickup box (ROS 2).

Port of the noetic pickup_box_spawner_node: samples box size/mass/yaw from
the catalog, spawns (or deletes) the Gazebo model through the ros_gz_bridge
service bridge (``/world/<world>/create`` and ``/world/<world>/remove``),
and serves SpawnNextBox / ClearCurrentBox / FinalizeCurrentBox /
GetCurrentBox.

State that the noetic node kept on the ROS 1 parameter server
(``/luggage/current_box``, ``/luggage/finalized_models``,
``/luggage/perception/size_eval/spawned``) is published as transient-local
JSON topics instead (migration plan section 9).
"""

from __future__ import division

import json
import math
import os
import random
import re
import subprocess
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Point, Pose, Quaternion
from luggage_msgs.msg import DetectedLuggage
from luggage_msgs.srv import (
    ClearCurrentBox,
    FinalizeCurrentBox,
    GetCurrentBox,
    ReleaseSimBox,
    SpawnNextBox,
    SyncPickupBox,
)
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SetEntityPose, SpawnEntity
from std_msgs.msg import String
from std_srvs.srv import SetBool

from luggage_description.box_catalog_utils import (
    box_catalog_entries,
    box_mass_model,
    box_size_range,
    default_box_catalog_path,
    load_box_catalog,
    sample_box_mass,
    sample_box_size,
)
from luggage_description.scene_tf_config_utils import (
    load_scene_tf_config,
    pickup_source_in_world,
    resolve_scene_tf_config_path,
)

from luggage_description.gazebo_spawn_collision import (
    BOX_CARRY_MASK, BOX_FULL_MASK)
from luggage_description.suitcase_visual import (
    OBSERVABLE_REFERENCE_VERSION,
    MeshReferenceError,
    pickup_box_pose,
    pickup_visual_sdf,
    resolve_observable_reference,
    size_tier_name,
    sized_model_name,
    visual_id_for_entry,
)

WORLD_NAME = "airport_loading"


def _quaternion_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return Quaternion(
        w=cr * cp * cy + sr * sp * sy,
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * sy,
    )


def _rpy_from_quaternion(q):
    sinr = 2.0 * (q.w * q.x + q.y * q.z)
    cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = (
        math.copysign(math.pi * 0.5, sinp)
        if abs(sinp) >= 1.0 else math.asin(sinp))
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return roll, pitch, math.atan2(siny, cosy)


def _angle_err(actual, expected):
    delta = (
        (float(actual) - float(expected) + math.pi) % (2.0 * math.pi)
        - math.pi)
    return abs(delta)


_GZ_POSE_BLOCK = re.compile(
    r"pose\s*\{([^{}]*(?:\{[^{}]*\}[^{}]*)*)\}", re.MULTILINE)
_GZ_NAME = re.compile(r'name:\s*"([^"]+)"')
_GZ_FIELD = re.compile(
    r"(x|y|z|w):\s*([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)")


def _parse_gz_pose_v(text):
    """Parse ``ign topic -e`` Pose_V text into {name: geometry_msgs/Pose}."""
    poses = {}
    for body in _GZ_POSE_BLOCK.findall(text or ""):
        named = _GZ_NAME.search(body)
        if named is None:
            continue
        pos_m = re.search(r"position\s*\{([^}]*)\}", body)
        ori_m = re.search(r"orientation\s*\{([^}]*)\}", body)
        pos = dict(_GZ_FIELD.findall(pos_m.group(1))) if pos_m else {}
        ori = dict(_GZ_FIELD.findall(ori_m.group(1))) if ori_m else {}
        pose = Pose()
        pose.position.x = float(pos.get("x", 0.0))
        pose.position.y = float(pos.get("y", 0.0))
        pose.position.z = float(pos.get("z", 0.0))
        pose.orientation.x = float(ori.get("x", 0.0))
        pose.orientation.y = float(ori.get("y", 0.0))
        pose.orientation.z = float(ori.get("z", 0.0))
        pose.orientation.w = float(ori.get("w", 1.0))
        poses[named.group(1)] = pose
    return poses


class PickupBoxSpawner(Node):

    def __init__(self):
        super().__init__("pickup_box_spawner")
        self._group = ReentrantCallbackGroup()

        self.declare_parameter("scene_tf_config", "")
        self.declare_parameter("box_catalog_config", "")
        self.declare_parameter("model_prefix", "pickup_box")
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("world", WORLD_NAME)
        self.declare_parameter("random_seed", -1)
        self.declare_parameter("yaw_mode", "")
        self.declare_parameter("yaw_range", [0.0, 0.0])
        self.declare_parameter("xy_jitter_range", [0.0, 0.0])
        # catalog: pick small/medium/large. continuous: envelope sample (box
        # visual only; mesh ignores it).
        self.declare_parameter("size_mode", "catalog")
        self.declare_parameter("sequence_ids", [""],
                               descriptor=None)
        # Eval-only next spawn override. Empty keeps catalog/sequence sampling.
        self.declare_parameter("next_catalog_id", "")
        self.declare_parameter("next_yaw", float("nan"))
        self.declare_parameter("next_xy_offset", [float("nan"), float("nan")])
        # Box visual: ogre2 can lag create. Mesh uses preloaded URIs (0).
        self.declare_parameter("visual_settle_sec", 2.0)
        # box: primitive AABB. mesh: pre-scaled model:// visual=collision.
        self.declare_parameter("visual_kind", "mesh")
        self.declare_parameter("models_root", "")
        self._render_asset_root=self.declare_parameter("render_asset_root", "").value
        self._carry_transition_lock = threading.Lock()
        self._rigid_attachment=None
        if self.declare_parameter('rigid_carry_attachment',False).value:
            from luggage_gazebo.rigid_attachment import FortressRigidAttachment
            robot_model=self.declare_parameter('physics_robot_model','').value
            self._rigid_attachment=FortressRigidAttachment(
                str(self.get_parameter('world').value),robot_model,
                evidence_dir=self.declare_parameter('attachment_evidence_dir', '').value)

        scene_cfg = self.get_parameter("scene_tf_config").value
        scene_cfg_path = scene_cfg or resolve_scene_tf_config_path()
        box_catalog_path = (
            self.get_parameter("box_catalog_config").value
            or default_box_catalog_path()
        )
        self._model_prefix = self.get_parameter("model_prefix").value
        self._world_frame = self.get_parameter("world_frame").value
        seed = self.get_parameter("random_seed").value
        self._rng = random.Random(seed if seed >= 0 else None)
        self._yaw_mode_override = self.get_parameter("yaw_mode").value
        yaw_range = self.get_parameter("yaw_range").value
        self._yaw_range_override = list(yaw_range) if yaw_range else []
        xy_jitter = self.get_parameter("xy_jitter_range").value
        self._xy_jitter = (
            (float(xy_jitter[0]), float(xy_jitter[1]))
            if len(xy_jitter) >= 2 else (0.0, 0.0))
        self._size_mode = str(
            self.get_parameter("size_mode").value).strip().lower() or "catalog"
        models_root = str(self.get_parameter("models_root").value or "")
        if not models_root:
            try:
                from ament_index_python.packages import (
                    get_package_share_directory)
                models_root = os.path.join(
                    get_package_share_directory("luggage_gazebo"), "models")
            except Exception:  # noqa: BLE001 - package share may be absent
                models_root = ""
        self._models_root_dir = models_root
        self._observable_cache = {}
        self._visual_kind = str(
            self.get_parameter("visual_kind").value).strip().lower() or "mesh"
        if self._visual_kind != "mesh":
            # Untextured primitive boxes were removed: YOLO-World cannot
            # reliably detect them, and the semantic chain is the
            # accepted perception path.
            self.get_logger().warning(
                "visual_kind=%s is not supported; forcing 'mesh' "
                "(thirdparty suitcase assets)" % self._visual_kind)
            self._visual_kind = "mesh"
        if self._visual_kind == "mesh" and self._size_mode == "continuous":
            self.get_logger().warning(
                "visual_kind=mesh ignores size_mode=continuous; using catalog")
            self._size_mode = "catalog"
        settle_raw = float(self.get_parameter("visual_settle_sec").value)
        self._visual_settle_sec = max(0.0, settle_raw)
        self._replace_settle_sec = 0.6
        self._place_persist_sec = 0.4
        self._place_read_timeout_sec = 0.5
        self._place_max_attempts = 4
        self._place_xy_tol_m = 0.02
        self._place_z_tol_m = 0.03
        self._place_tilt_tol_rad = 0.087  # 5 deg vs requested roll/pitch
        self._place_yaw_tol_rad = 0.12
        self._latest_world_poses = {}
        self._pose_lock = threading.Lock()
        self._query_gz_poses = True
        self._world_name = str(
            self.get_parameter("world").value) or WORLD_NAME
        self._current_box = None
        self._current_model = None
        self._current_ref = None
        self._release_state = None
        self._release_lock = threading.Lock()
        # Perception-measured geometry backfilled by sync_detected_pickup_box.
        # Cleared on spawn/clear/finalize: a fresh instance is unmeasured.
        self._measured = None
        self._finalized_models = []
        self._sequence = 0
        self._generation = 0
        self._published_id = None

        scene_config = load_scene_tf_config(scene_cfg_path)
        self._catalog_config = load_box_catalog(box_catalog_path, scene_config)
        self._source_xyz, self._source_rpy = pickup_source_in_world(scene_config)
        self._entries = box_catalog_entries(self._catalog_config)
        self._size_range = box_size_range(self._catalog_config)
        self._mass_model = box_mass_model(self._catalog_config)
        self._sequence_ids = [
            str(v) for v in self.get_parameter("sequence_ids").value if str(v)
        ]
        self._entries_by_id = {entry["id"]: entry for entry in self._entries}
        if not self._entries:
            raise RuntimeError("box catalog is empty")

        world = self.get_parameter("world").value
        transient = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._box_pub = self.create_publisher(
            String, "/luggage/current_box", transient)
        self._finalized_pub = self.create_publisher(
            String, "/luggage/finalized_models", transient)
        self._release_pub = self.create_publisher(String,'/luggage/simulation_release',transient)
        self._size_eval_pub = self.create_publisher(
            String, "/luggage/perception/size_eval/spawned", transient)

        self._create_cli = self.create_client(
            SpawnEntity, "/world/%s/create" % world, callback_group=self._group)
        self._delete_cli = self.create_client(
            DeleteEntity, "/world/%s/remove" % world, callback_group=self._group)
        self._set_pose_cli = self.create_client(
            SetEntityPose, "/world/%s/set_pose" % world,
            callback_group=self._group)

        self.create_service(
            SpawnNextBox, "/pickup_box_spawner/spawn_next_box", self.handle_spawn_next,
            callback_group=self._group)
        self.create_service(
            ClearCurrentBox, "/pickup_box_spawner/clear_current_box", self.handle_clear,
            callback_group=self._group)
        self.create_service(
            FinalizeCurrentBox, "/pickup_box_spawner/finalize_current_box", self.handle_finalize,
            callback_group=self._group)
        self.create_service(ReleaseSimBox, '/pickup_box_spawner/release_sim_box',
                            self.handle_release_sim_box, callback_group=self._group)
        self.create_service(
            GetCurrentBox, "/pickup_box_spawner/get_current_box", self.handle_get_current,
            callback_group=self._group)
        self.create_service(
            SetBool, "/pickup_box_spawner/set_p04_carry_filter",
            self.handle_set_p04_carry_filter, callback_group=self._group)
        self.create_service(
            SyncPickupBox, "/pickup_box_spawner/sync_detected_pickup_box",
            self.handle_sync_detected, callback_group=self._group)

        self._publish_box_state()
        self.get_logger().info(
            "pickup_box_spawner ready (visual_kind=%s size_mode=%s)"
            % (self._visual_kind, self._size_mode))

    # ------------------------------------------------------------------
    # gz service helpers (blocking on a reentrant group)
    # ------------------------------------------------------------------

    def _call(self, client, request, timeout=15.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        event = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _f: event.set())
        if not event.wait(timeout=timeout):
            return None
        return future.result()

    def _spawn_model(self, model_name, pose, sdf=None, sdf_path=None, timeout=15.0):
        req = SpawnEntity.Request()
        req.entity_factory.name = model_name
        if sdf is not None:
            req.entity_factory.sdf = sdf
        else:
            req.entity_factory.sdf_filename = sdf_path
        req.entity_factory.pose = pose
        resp = self._call(self._create_cli, req, timeout=timeout)
        if resp is None or not resp.success:
            return "create failed for '%s'" % model_name
        return None

    def _replace_model_at(self, model_name, pose):
        req = SetEntityPose.Request()
        req.entity.name = model_name
        req.entity.type = Entity.MODEL
        req.pose = pose
        resp = self._call(self._set_pose_cli, req, timeout=5.0)
        if resp is None or not resp.success:
            return "set_pose failed for '%s'" % model_name
        return None

    def _on_pose_info(self, msg):
        with self._pose_lock:
            for stamped in msg.transforms:
                pose = Pose()
                pose.position.x = float(stamped.transform.translation.x)
                pose.position.y = float(stamped.transform.translation.y)
                pose.position.z = float(stamped.transform.translation.z)
                pose.orientation.x = float(stamped.transform.rotation.x)
                pose.orientation.y = float(stamped.transform.rotation.y)
                pose.orientation.z = float(stamped.transform.rotation.z)
                pose.orientation.w = float(stamped.transform.rotation.w)
                self._latest_world_poses[str(stamped.child_frame_id)] = pose

    def _refresh_world_poses(self):
        """One-shot /world/<w>/pose/info via gz; no ROS bridge flood."""
        world = getattr(self, "_world_name", WORLD_NAME)
        topic = "/world/%s/pose/info" % world
        try:
            proc = subprocess.run(
                ["ign", "topic", "-e", "-t", topic, "--num", "1"],
                capture_output=True, text=True, timeout=2.0,
                check=False)
        except (OSError, subprocess.TimeoutExpired):
            return
        parsed = _parse_gz_pose_v(proc.stdout or "")
        if not parsed:
            return
        with self._pose_lock:
            self._latest_world_poses.update(parsed)

    def _lookup_model_pose(self, model_name):
        name = str(model_name)
        with self._pose_lock:
            if name in self._latest_world_poses:
                return self._latest_world_poses[name]
            keys = [
                key for key in self._latest_world_poses
                if key == name or key.startswith(name + "::")
            ]
            if not keys:
                return None
            key = min(keys, key=len)
            return self._latest_world_poses[key]

    def _read_model_pose(self, model_name, timeout=None):
        if getattr(self, "_query_gz_poses", False):
            self._refresh_world_poses()
            return self._lookup_model_pose(model_name)
        if timeout is None:
            timeout = self._place_read_timeout_sec
        deadline = time.monotonic() + max(0.0, float(timeout))
        while True:
            pose = self._lookup_model_pose(model_name)
            if pose is not None:
                return pose
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.02)

    def _pose_mismatch(self, actual, requested):
        dx = float(actual.position.x) - float(requested.position.x)
        dy = float(actual.position.y) - float(requested.position.y)
        dz = float(actual.position.z) - float(requested.position.z)
        xy = math.hypot(dx, dy)
        ar, ap, ay = _rpy_from_quaternion(actual.orientation)
        rr, rp, ry = _rpy_from_quaternion(requested.orientation)
        tilt = max(_angle_err(ar, rr), _angle_err(ap, rp))
        yaw = _angle_err(ay, ry)
        reasons = []
        if xy > self._place_xy_tol_m:
            reasons.append("xy=%.3f" % xy)
        if abs(dz) > self._place_z_tol_m:
            reasons.append("z=%.3f" % dz)
        if tilt > self._place_tilt_tol_rad:
            reasons.append("tilt=%.3f" % tilt)
        if yaw > self._place_yaw_tol_rad:
            reasons.append("yaw=%.3f" % yaw)
        if not reasons:
            return None
        return ",".join(reasons)

    def _enforce_intended_pose(self, model_name, pose):
        """Closed-loop placement vs /world/<w>/pose/info. Fail closed.

        Reviews 2026-09-10: verify entity identity, XY, roll/pitch, and
        persistence; retry a bounded number of times; do not continue
        with an unplaceable trial.
        """
        last_err = "PLACE_VERIFY_FAILED: no attempt"
        attempts = max(1, int(self._place_max_attempts))
        for attempt in range(attempts):
            actual = self._read_model_pose(model_name)
            if actual is None:
                last_err = (
                    "PLACE_VERIFY_FAILED: entity '%s' absent from pose/info"
                    % model_name)
            else:
                mismatch = self._pose_mismatch(actual, pose)
                if mismatch is None:
                    if self._place_persist_sec > 0.0:
                        time.sleep(self._place_persist_sec)
                    held = self._read_model_pose(model_name)
                    if held is None:
                        last_err = (
                            "PLACE_VERIFY_FAILED: entity '%s' disappeared"
                            % model_name)
                    else:
                        persist = self._pose_mismatch(held, pose)
                        if persist is None:
                            return None
                        last_err = (
                            "PLACE_VERIFY_FAILED: pose not persistent (%s)"
                            % persist)
                else:
                    last_err = "PLACE_VERIFY_FAILED: %s" % mismatch
            if attempt + 1 >= attempts:
                break
            replace_err = self._replace_model_at(model_name, pose)
            if replace_err is not None:
                last_err = "PLACE_VERIFY_FAILED: %s" % replace_err
            if self._replace_settle_sec > 0.0:
                time.sleep(self._replace_settle_sec)
        return last_err

    def _delete_model(self, model_name, timeout=15.0):
        req = DeleteEntity.Request()
        req.entity.name = model_name
        # Default type is NONE=0; Fortress then looks up "name of type 0"
        # and logs "Entity named [...] of type [0] not found" while the
        # ROS service can still return success. The model stays in the
        # world, the next spawn stacks on it, and RTF collapses.
        req.entity.type = Entity.MODEL
        resp = self._call(self._delete_cli, req, timeout=timeout)
        if resp is None or not resp.success:
            return "delete failed for '%s'" % model_name
        return None

    # ------------------------------------------------------------------
    # State topics (replace the ROS 1 param server)
    # ------------------------------------------------------------------

    def _publish_box_state(self):
        """Publish the box-instance record (schema 2).

        Privilege boundary (docs/architecture/privilege_boundary.md): the
        latched topic carries ONLY instance identity plus the perception
        MEASURED geometry. GT spawn fields (size/pose/mass/model_name/
        gt_reference) live behind the GetCurrentBox pull service for sim
        physics backends, eval fixtures, scoring, and viz.
        """
        box_id = ""
        if self._current_box is not None:
            box_id = str(getattr(self._current_box, "id", "") or "")
        if self._published_id is None or box_id != self._published_id:
            self._generation += 1
            self._published_id = box_id
        payload = {"schema": 2, "id": box_id}
        measured = getattr(self, "_measured", None)
        if measured is not None:
            payload["measured"] = dict(measured)
        payload["generation"] = int(self._generation)
        self._box_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    # ------------------------------------------------------------------
    # Box sampling (same logic as noetic)
    # ------------------------------------------------------------------

    def _choose_entry(self):
        try:
            forced = str(self.get_parameter("next_catalog_id").value or "")
        except Exception:  # noqa: BLE001 - param may be undeclared on old overlay
            forced = ""
        forced = forced.strip()
        if forced:
            if forced not in self._entries_by_id:
                raise RuntimeError("unknown next_catalog_id '%s'" % forced)
            return self._entries_by_id[forced]
        if self._sequence_ids:
            entry_id = self._sequence_ids[
                self._sequence % len(self._sequence_ids)]
            if entry_id not in self._entries_by_id:
                raise RuntimeError(
                    "unknown sequence box id '%s'" % entry_id)
            return self._entries_by_id[entry_id]
        total = sum(max(0.0, entry["weight"]) for entry in self._entries)
        if total <= 0.0:
            return self._rng.choice(self._entries)
        pick = self._rng.uniform(0.0, total)
        running = 0.0
        for entry in self._entries:
            running += max(0.0, entry["weight"])
            if pick <= running:
                return entry
        return self._entries[-1]

    def _sample_yaw_offset(self, entry):
        mode = (
            self._yaw_mode_override or entry.get("yaw_mode", "discrete")
        ).strip().lower()
        if mode == "continuous":
            if self._yaw_range_override and len(self._yaw_range_override) == 2:
                lo, hi = (float(self._yaw_range_override[0]),
                          float(self._yaw_range_override[1]))
            else:
                lo, hi = entry.get("yaw_range", [-3.14159265, 3.14159265])
            return self._rng.uniform(float(lo), float(hi))
        allowed = entry.get("allowed_yaws") or [0.0]
        return self._rng.choice(allowed)

    def _entry_pose(self, entry, size=None):
        """Return (pose, world_yaw) for a lying box on the pickup platform.

        Link origin is the AABB center, so z is platform-top + height/2.
        """
        yaw_offset = self._sample_yaw_offset(entry)
        try:
            forced_yaw = float(self.get_parameter("next_yaw").value)
        except Exception:  # noqa: BLE001
            forced_yaw = float("nan")
        if forced_yaw == forced_yaw:
            yaw_offset = forced_yaw
        size = list(size) if size is not None else entry["size"]
        dx = (
            self._rng.uniform(-self._xy_jitter[0], self._xy_jitter[0])
            if self._xy_jitter[0] else 0.0)
        dy = (
            self._rng.uniform(-self._xy_jitter[1], self._xy_jitter[1])
            if self._xy_jitter[1] else 0.0)
        try:
            xy = list(self.get_parameter("next_xy_offset").value or [])
        except Exception:  # noqa: BLE001
            xy = []
        if len(xy) >= 2:
            fdx, fdy = float(xy[0]), float(xy[1])
            if fdx == fdx and fdy == fdy:
                dx, dy = fdx, fdy
        xyz, rpy = pickup_box_pose(
            self._source_xyz, self._source_rpy, size, yaw_offset, (dx, dy))
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = xyz
        pose.orientation = _quaternion_from_rpy(*rpy)
        return pose, rpy[2]

    def _sample_box(self):
        """Return (entry, size, mass_kg, generated, id_suffix)."""
        entry = self._choose_entry()
        if self._size_mode != "continuous":
            size = list(entry["size"])
            mass = float(entry.get("mass_kg", 0.0))
            return entry, size, mass, False, entry["id"]
        size = sample_box_size(self._size_range, self._rng)
        mass = sample_box_mass(size, self._mass_model, self._rng)
        return entry, size, mass, True, "gen"

    def _box_sdf(self, model_name, size, mass_kg, visual_id,
                 collide_bitmask=BOX_FULL_MASK):
        """Inline SDF. Mesh references a pre-scaled model:// URI.

        ``ELFIN_BOX_CONTACT_TOPIC`` adds an observation contact sensor on the
        existing collision (default unset: the SDF is unchanged).
        ``ELFIN_BOX_SDF_DUMP`` saves the exact text that is spawned.
        ``collide_bitmask`` applies to every body/rim collision. ``BOX_FULL_MASK``
        still hits p04; ``BOX_CARRY_MASK`` does not.
        """
        topic = os.environ.get("ELFIN_BOX_CONTACT_TOPIC", "").strip() or None
        # [contact-recess 2026-10-19] The carry/spawn body uses the SAME
        # collision approximation as the released body (manifest tier
        # constants; resolved from the SAME observable reference the GT
        # reporter uses, cached) so the static->dynamic swap adds no
        # volume. Fail-closed: an unresolvable reference refuses the
        # spawn rather than falling back to a mismatched shape.
        recess_lid_offset = self._observable_reference(
            size, visual_id)["lid_offset"]
        sdf = pickup_visual_sdf(
            model_name, size, mass_kg, visual_id,
            visual_kind=self._visual_kind,
            contact_topic=topic,
            collide_bitmask=collide_bitmask,
            collision_kind="box_recess",
            lid_offset=recess_lid_offset,
        )
        from luggage_gazebo.render_assets import isolate_visual_assets
        sdf=isolate_visual_assets(sdf,asset_root=getattr(self,'_render_asset_root',''),
            models_root=self._models_root_dir)
        dump = os.environ.get("ELFIN_BOX_SDF_DUMP", "").strip()
        if dump:
            parent = os.path.dirname(dump)
            if parent:
                os.makedirs(parent, exist_ok=True)
            with open(dump, "w", encoding="utf-8") as handle:
                handle.write(sdf)
        return sdf

    def _gt_size(self, size, visual_id):
        """Size written to GetCurrentBox: the mesh's observable geometry.

        The sized suitcase STLs have an AABB exactly equal to the catalog
        size, but a top-down camera observes the *surface* (rounded lid,
        tapered sides). The GT therefore reports the deterministic
        STL-derived observable reference (see
        ``mesh_observable_reference``): lid-plane width/depth and the
        observable height from the lid plane down. Physics keeps the
        catalog-sized collision; only the reported GT changes.

        PF-R5A: fail closed - an unresolvable reference raises
        MeshReferenceError and the spawn fails explicitly. Catalog
        dimensions are never substituted.
        """
        ref = self._observable_reference(size, visual_id)
        return [ref["width"], ref["depth"], ref["height"]]

    def _observable_reference(self, size, visual_id):
        """Cached observable reference for one sized model.

        Raises :class:`MeshReferenceError` when the reference cannot be
        resolved (unknown visual, unknown tier, missing/corrupt/malformed
        STL) — no fallback, ever. The cache key carries the resolved
        tier: same visual across tiers must never reuse another tier's
        dimensions or SHA-256.
        """
        tier = size_tier_name(size)
        key = (str(visual_id), str(tier), OBSERVABLE_REFERENCE_VERSION)
        if key in self._observable_cache:
            return self._observable_cache[key]
        ref = resolve_observable_reference(
            self._models_root_dir, size, visual_id)
        self._observable_cache[key] = ref
        return ref

    # ------------------------------------------------------------------
    # Service handlers
    # ------------------------------------------------------------------

    def handle_clear(self, _req, _response):
        # An unresolved native injection may still take effect. Clearing or
        # replacing its child would destroy the identity needed for reconciliation.
        rigid = getattr(self, '_rigid_attachment', None)
        if rigid is None:
            return self._clear_current_box(_req, _response)
        response = ClearCurrentBox.Response()
        if not self._carry_transition_lock.acquire(blocking=False):
            response.message = 'CARRY_TRANSITION_IN_PROGRESS'
            return response
        try:
            if rigid.blocks_replacement(self._current_model):
                response.message = 'RIGID_ATTACHMENT_ALREADY_OWNED'
                return response
            return self._clear_current_box(_req, _response)
        finally:
            self._carry_transition_lock.release()

    def _clear_current_box(self, _req, _response):
        response = ClearCurrentBox.Response()
        self._measured = None
        if not self._current_model:
            self._current_box = None
            self._current_ref = None
            self._publish_box_state()
            response.success = True
            response.message = "no current pickup box"
            return response
        err = self._delete_model(self._current_model)
        if err:
            response.success = False
            response.message = err
            return response
        self.get_logger().info(
            "Deleted current pickup box '%s'" % self._current_model)
        self._current_model = None
        self._current_box = None
        self._publish_box_state()
        response.success = True
        response.message = "cleared current pickup box"
        return response

    def handle_release_sim_box(self, request, response):
        if not self._release_lock.acquire(blocking=False):
            response.message='RELEASE_PENDING_OR_UNRESOLVED';return response
        if not self._carry_transition_lock.acquire(blocking=False):
            self._release_lock.release()
            response.message = 'CARRY_TRANSITION_IN_PROGRESS'
            return response
        try:
            return self._release_sim_box(request,response)
        finally:
            self._carry_transition_lock.release()
            self._release_lock.release()

    def _release_sim_box(self, request, response):
        """Physics-only handover, bound to the current instance generation."""
        from luggage_gazebo.entity_replacement import probe_model
        from luggage_gazebo.simulation_release import release_model
        from luggage_gazebo.rigid_attachment import PHYSICAL_RELEASE_BUDGET_SEC
        deadline = time.monotonic() + PHYSICAL_RELEASE_BUDGET_SEC
        identity=lambda:(str(self._current_model or ''),int(self._generation))
        expected=(request.model_name,int(request.expected_generation))
        if identity()!=expected:
            response.message='RELEASE_INSTANCE_MISMATCH';return response
        previous=getattr(self,'_release_state',None)
        if previous is not None and previous['identity']==expected:
            response.success=previous['success']
            response.message=previous['reason'];return response
        # Record pending before any delete. Duplicate calls never issue a second
        # destructive replacement after a timeout or ambiguous creation result.
        state=dict(identity=expected,success=False,reason='RELEASE_PENDING_OR_UNRESOLVED')
        self._release_state=state
        def create(values,sdf,budget):
            pose=Pose();pose.position.x,pose.position.y,pose.position.z=values[:3]
            pose.orientation=_quaternion_from_rpy(*values[3:])
            return self._spawn_model(request.model_name,pose,sdf=sdf,timeout=budget/2)
        try:
            if self._rigid_attachment is not None:
                self._rigid_attachment.detach(request.model_name, deadline=deadline)
            if time.monotonic() >= deadline:
                raise RuntimeError('PHYSICAL_RELEASE_PRODUCER_DEADLINE')
            report=release_model(model=request.model_name,generation=expected[1],identity=identity,
                sdf=self._box_sdf(request.model_name,self._spawn_size,self._spawn_mass,self._spawn_visual),
                probe=lambda budget:probe_model(request.model_name,budget),
                delete=lambda budget:self._delete_model(request.model_name,timeout=budget/2),create=create,
                timeout=deadline-time.monotonic())
        except Exception as error:
            report=dict(success=False,reason='SIM_RELEASE_ERROR:'+str(error))
        state.update(success=report['success'],reason=report['reason'])
        self._release_pub.publish(String(data=json.dumps(report,sort_keys=True)))
        response.success=state['success'];response.message=state['reason']
        return response

    def handle_finalize(self, _req, _response):
        """Clear the pickup role without deleting the placed Gazebo model."""
        if getattr(self, '_rigid_attachment', None) is None:
            return self._finalize_current_box(_req, _response)
        if not self._carry_transition_lock.acquire(blocking=False):
            response = FinalizeCurrentBox.Response()
            response.message = 'CARRY_TRANSITION_IN_PROGRESS'
            return response
        try:
            return self._finalize_current_box(_req, _response)
        finally:
            self._carry_transition_lock.release()

    def _finalize_current_box(self, _req, _response):
        response = FinalizeCurrentBox.Response()
        rigid = getattr(self, '_rigid_attachment', None)
        if rigid is not None and rigid.blocks_replacement(self._current_model):
            response.message = 'RIGID_ATTACHMENT_ALREADY_OWNED'
            return response
        self._measured = None
        if not self._current_model:
            response.success = False
            response.message = "no current pickup box to finalize"
            response.model_name = ""
            return response
        model_name = self._current_model
        record = {
            "model_name": model_name,
            "id": self._current_box.id if self._current_box else model_name,
            "size": (
                [self._current_box.width, self._current_box.depth,
                 self._current_box.height] if self._current_box else []),
            "mass_kg": getattr(self, "_current_mass", 0.0),
        }
        self._finalized_models.append(record)
        self._finalized_pub.publish(
            String(data=json.dumps(self._finalized_models, sort_keys=True)))
        self._current_model = None
        self._current_box = None
        self._publish_box_state()
        self.get_logger().info(
            "Finalized Gazebo model '%s' without deletion (total=%d)"
            % (model_name, len(self._finalized_models)))
        response.success = True
        response.message = "finalized %s without deletion" % model_name
        response.model_name = model_name
        return response

    def handle_get_current(self, _req, _response):
        response = GetCurrentBox.Response()
        response.generation = int(self._generation)
        if self._current_box is None:
            response.box = DetectedLuggage()
            response.success = False
            response.message = "no current pickup box"
            return response
        response.box = self._current_box
        response.success = True
        response.message = "current pickup box (GT pull; measured rides the topic)"
        response.mass_kg = float(getattr(self, "_current_mass", 0.0) or 0.0)
        response.model_name = str(self._current_model or "")
        return response

    def handle_sync_detected(self, request, _response):
        """Backfill perception-measured geometry onto the current instance.

        CAS on generation (the caller's expected_generation must equal the
        spawner's current generation) so a stale sync can never leak onto a
        newer box. Catalog priors are rejected per the DetectedLuggage
        geometry contract: height must be measured (height_valid).
        """
        response = SyncPickupBox.Response()
        response.generation = int(self._generation)
        box = getattr(request, "box", None)
        if self._current_box is None:
            response.success = False
            response.message = "NO_CURRENT_BOX"
            return response
        expected = int(getattr(request, "expected_generation", 0) or 0)
        if expected != int(self._generation):
            response.success = False
            response.message = "GENERATION_MISMATCH expected=%d current=%d" % (
                expected, self._generation)
            return response
        if not bool(getattr(box, "height_valid", False)):
            response.success = False
            response.message = (
                "DETECT_FULL_GEOMETRY_REQUIRED: height_valid=false")
            return response
        dims = [
            float(getattr(box, "width", 0.0) or 0.0),
            float(getattr(box, "depth", 0.0) or 0.0),
            float(getattr(box, "height", 0.0) or 0.0),
        ]
        if not all(math.isfinite(v) and v > 0.0 for v in dims):
            response.success = False
            response.message = (
                "DETECT_FULL_GEOMETRY_REQUIRED: dims=%s" % (dims,))
            return response
        self._measured = {
            "width": dims[0],
            "depth": dims[1],
            "height": dims[2],
            "height_source": int(getattr(box, "height_source", 0) or 0),
            "yaw_valid": bool(getattr(box, "yaw_valid", False)),
            "stamp_sec": time.time(),
        }
        # Same instance epoch: republish without bumping generation.
        self._publish_box_state()
        self.get_logger().info(
            "sync_detected_pickup_box: measured %.3fx%.3fx%.3f onto %s (gen %d)"
            % (dims[0], dims[1], dims[2], self._current_box.id,
               self._generation))
        response.success = True
        response.generation = int(self._generation)
        response.message = "measured geometry synced"
        return response

    def handle_set_p04_carry_filter(self, request, response):
        # Reject concurrent callbacks before either can replace the cargo entity.
        if not self._carry_transition_lock.acquire(blocking=False):
            response.success = False
            response.message = 'CARRY_TRANSITION_IN_PROGRESS'
            return response
        try:
            return self._set_p04_carry_filter(request, response)
        finally:
            self._carry_transition_lock.release()

    def _set_p04_carry_filter(self, request, response):
        """Respawn the current static box so its mask is read at creation.

        gz-sim applies collide_bitmask only when the collision is created.
        True excludes p04 from every body/rim. The joint profile creates a
        dynamic gravity-free body and acknowledges a native fixed connection;
        legacy keeps static SetPose following. Release revokes the connection
        before replacing with the free dynamic body and restoring full masks.
        """
        from luggage_gazebo.rigid_attachment import CARRY_PREPARATION_BUDGET_SEC
        deadline = time.monotonic() + CARRY_PREPARATION_BUDGET_SEC
        mask = BOX_CARRY_MASK if request.data else BOX_FULL_MASK
        model = getattr(self, "_current_model", "") or ""
        size = getattr(self, "_spawn_size", None)
        if not model or not size:
            response.success = False
            response.message = "no current pickup box"
            return response
        try:
            sdf = self._box_sdf(
                model, size, self._spawn_mass, self._spawn_visual,
                collide_bitmask=mask)
            if self._rigid_attachment is not None and request.data:
                from luggage_gazebo.rigid_attachment import dynamic_carry_sdf
                sdf=dynamic_carry_sdf(sdf)
        except (TypeError, ValueError) as exc:
            response.success = False
            response.message = str(exc)
            return response
        if self._rigid_attachment is not None:
            try:
                if request.data:
                    self._rigid_attachment.reserve(model)
                elif self._rigid_attachment.pending_model is not None:
                    raise RuntimeError('RIGID_ATTACHMENT_ALREADY_OWNED')
            except (RuntimeError, OSError, ValueError) as error:
                response.success = False
                response.message = str(error)
                return response
        from luggage_gazebo.entity_replacement import probe_model, replace_entity

        def as_pose(values):
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = values[:3]
            pose.orientation = _quaternion_from_rpy(*values[3:])
            return pose

        report = replace_entity(
            probe=lambda budget: probe_model(model, budget),
            # _call may spend its timeout on both discovery and response.
            delete=lambda budget: self._delete_model(model, timeout=budget / 2),
            create=lambda values, budget: self._spawn_model(
                model, as_pose(values), sdf=sdf, timeout=budget / 2),
            pose_matches=lambda actual, expected: self._pose_mismatch(
                as_pose(actual), as_pose(expected)) is None,
            persistence=self._place_persist_sec,
            timeout=max(0., deadline-time.monotonic()))
        report.update(model=model, collide_bitmask=mask)
        if self._rigid_attachment is not None and request.data:
            self._rigid_attachment.record_replacement(report)
        path = os.environ.get("ELFIN_CARRY_REPLACEMENT_TRACE", "")
        if path:
            try:
                with open(path, "a", encoding="utf-8") as handle:
                    handle.write(json.dumps(report) + "\n")
            except OSError as exc:
                self.get_logger().warning("carry replacement capture failed: %s" % exc)
        if not report['success']:
            response.success = False
            response.message = "CARRY_ENTITY_%s" % report['reason']
            return response
        if self._rigid_attachment is not None and request.data:
            try:
                self._rigid_attachment.attach(model, deadline=deadline)
            except Exception as error:
                response.success=False
                response.message='RIGID_ATTACHMENT_UNCONFIRMED:'+str(error)
                return response
        self._carry_bitmask = mask
        response.success = True
        response.message = "body_collision collide_bitmask %d" % mask
        return response

    def handle_spawn_next(self, _req, _response):
        response = SpawnNextBox.Response()
        # PF-R5A-FIX2: sampling below advances the RNG; snapshot it so a
        # mesh-reference failure rolls back to the exact pre-call state.
        # A retry then selects the SAME candidate instead of silently
        # walking past a missing/invalid asset.
        rng_state = self._rng.getstate()
        entry, size, mass_kg, _generated, id_suffix = self._sample_box()
        pose, yaw = self._entry_pose(entry, size)
        visual_id = visual_id_for_entry(entry)
        # PF-R5A-FIX1 fail-closed: resolve and validate the prospective
        # mesh reference BEFORE clearing the current instance or any
        # delete/create/publication/state/sequence mutation. A bad
        # reference must leave the existing model and state untouched.
        try:
            gt_size = self._gt_size(size, visual_id)
        except MeshReferenceError as exc:
            self._rng.setstate(rng_state)
            self.get_logger().error(
                "spawn rejected (mesh observable GT fail-closed): %s" % exc)
            response.success = False
            response.message = "MESH_REFERENCE_UNAVAILABLE: %s" % exc
            return response

        # Prepare all visual resources before deleting the old instance. A
        # missing/corrupt asset must not advance the trial or clear a box.
        model_name = "%s_%04d_%s" % (self._model_prefix,self._sequence+1,id_suffix)
        try:
            spawn_sdf=self._box_sdf(model_name,size,mass_kg,visual_id)
        except Exception as error:
            self._rng.setstate(rng_state)
            response.success=False
            response.message='VISUAL_ASSET_PREPARATION_FAILED:'+str(error)
            return response
        # Reference validated: now clear the previous instance.
        clear = self.handle_clear(None, None)
        if not clear.success:
            response.success = False
            response.message = clear.message
            return response
        self._sequence += 1
        model_name = "%s_%04d_%s" % (
            self._model_prefix, self._sequence, id_suffix)
        try:
            err = self._spawn_model(
                model_name, pose,
                sdf=spawn_sdf)
        except Exception as exc:  # noqa: BLE001 - service boundary
            response.success = False
            response.message = str(exc)
            return response
        if err:
            response.success = False
            response.message = err
            return response

        if self._visual_settle_sec > 0.0:
            time.sleep(self._visual_settle_sec)

        # PF-R10 g3: closed-loop placement vs /world/<w>/pose/info.
        # One-shot set_pose after settle did not hold under contact
        # physics. Verify identity/XY/tilt/yaw and persistence; retry a
        # bounded number of times; fail the trial if the requested pose
        # cannot be established. Do not publish an unplaceable box.
        place_err = self._enforce_intended_pose(model_name, pose)
        if place_err is not None:
            self.get_logger().error("pickup_box_spawner: %s" % place_err)
            # Leave the unpublished model in the world so the eval can dump
            # RGB/depth of a physical flip, then the next spawn/clear deletes
            # it. Do not publish box state: this is not a scored instance.
            self._current_model = model_name
            self._current_box = None
            self._current_ref = None
            response.success = False
            response.message = "%s model=%s" % (place_err, model_name)
            return response

        # Observable reference: the lid plane sits lid_offset below the
        # AABB top, so the observable top/center come from the lid plane
        # and the observable height (lid plane down to the AABB bottom).
        ref = self._observable_reference(size, visual_id)
        observable_top_z = (
            pose.position.z + float(size[2]) * 0.5 - ref["lid_offset"])

        box = DetectedLuggage()
        box.id = model_name
        box.pose = pose
        # Report the observable box: its center keeps XY/yaw from the
        # spawn; Z moves to the observable box's midpoint.
        box.pose.position.z = observable_top_z - gt_size[2] * 0.5
        box.width = gt_size[0]
        box.depth = gt_size[1]
        box.height = gt_size[2]
        box.yaw_valid = True
        short = min(abs(gt_size[0]), abs(gt_size[1]))
        box.aspect_ratio = (
            max(abs(gt_size[0]), abs(gt_size[1])) / short
            if short > 1e-12 else 1.0)
        # Platform-free contract (E0/E4): this is eval-side Gazebo truth,
        # standing in for what a perfect sensor would measure, so it
        # carries full validity. Online nodes never read it for geometry
        # (E5); eval drivers compare it against the detector output.
        box.header.frame_id = "world"
        box.top_surface_pose = Pose(
            position=Point(
                x=pose.position.x, y=pose.position.y,
                z=observable_top_z),
            orientation=pose.orientation,
        )
        box.top_surface_valid = True
        box.top_surface_confidence = 1.0
        box.height_valid = True
        box.height_confidence = 1.0
        box.height_source = DetectedLuggage.HEIGHT_SOURCE_MEASURED_SUPPORT
        self._current_model = model_name
        self._spawn_size = list(size)
        self._spawn_visual = visual_id
        self._spawn_mass = mass_kg
        self._carry_bitmask = BOX_FULL_MASK
        self._current_ref = self._observable_reference(size, visual_id)
        self._current_box = box
        self._current_mass = mass_kg
        self._publish_box_state()
        # Ground truth for evaluating perception, on a separate topic so
        # nothing in the control chain can read the spawned size by accident.
        self._size_eval_pub.publish(String(data=json.dumps({
            "model_name": model_name,
            "catalog_id": entry["id"],
            "visual_id": visual_id,
            "visual_kind": self._visual_kind,
            "gz_model": (
                sized_model_name(visual_id, size_tier_name(size) or "")
                if self._visual_kind == "mesh" else ""),
            "command_size": [float(v) for v in size],
            "width": box.width,
            "depth": box.depth,
            "height": box.height,
            "mass_kg": float(mass_kg),
            "yaw": float(yaw),
            # PF-R5A: deterministic GT-reference identity.
            "gt_reference_version": self._current_ref["version"],
            "gt_reference_stl_sha256": self._current_ref["stl_sha256"],
        }, sort_keys=True)))
        self.get_logger().info(
            "Spawned %s visual=%s/%s size=%.3fx%.3fx%.3f gt=%.3fx%.3fx%.3f "
            "mass=%.2fkg yaw=%.3f rad mode=%s"
            % (model_name, self._visual_kind, visual_id,
               size[0], size[1], size[2],
               box.width, box.depth, box.height,
               mass_kg, yaw, self._size_mode))
        response.box = box
        response.success = True
        response.message = "spawned %s" % model_name
        return response


def main(argv=None):
    rclpy.init(args=argv)
    node = PickupBoxSpawner()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
