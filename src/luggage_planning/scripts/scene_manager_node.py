#!/usr/bin/env python3
"""Sync configured static container, pedestal and pickup platform into MoveIt.

Humble port of the ROS 1 scene_manager. Pickup-box attach/detach stays on
PlanningSceneClient inside vacuum_controller; this node only owns:

- container collision mesh
- pedestal AABB
- pickup platform BOX (bottom-frame configuration, world collision centre)
- placed-box collision objects
- pickup_box <-> (container + placed_*) ACM for descend contact
"""

from __future__ import division

import threading
import math
import time
import json

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool

from luggage_description.scene_mesh_utils import (
    container_collision_mesh_path,
    container_model_name,
    require_existing_mesh,
)
from luggage_description.scene_tf_config_utils import (
    load_scene_tf_config,
    resolve_scene_tf_config_path,
)
from luggage_planning.motion.static_workspace import static_workspace_boxes
from luggage_planning.motion.static_scene_sync import (
    STATIC_SYNC_TIMEOUT_S, STATIC_SCENE_READINESS_TIMEOUT_S, sync_static_workspace,
)
from luggage_msgs.srv import (
    AddSceneBoxV2, RemoveSceneBoxV2, SyncStaticScene,
)
from luggage_planning.motion.planning_scene_client import (
    BOX_OBJECT_ID,
    PlanningSceneClient,
    load_stl_mesh_msg,
    static_sync_failure_is_permanent,
)


class SceneManagerNode(Node):

    def __init__(self):
        super().__init__("scene_manager")
        group = ReentrantCallbackGroup()

        self.declare_parameter("scene_tf_config", "")
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("pickup_object_id", BOX_OBJECT_ID)
        self.declare_parameter("container_collision_mesh", "")
        self.declare_parameter("mesh_max_faces", 0)
        self.declare_parameter("auto_sync", True)
        self.declare_parameter("static_sync_timeout_s", STATIC_SYNC_TIMEOUT_S)
        self._sync_timeout_s = float(self.get_parameter("static_sync_timeout_s").value)
        if not math.isfinite(self._sync_timeout_s) or not 0 < self._sync_timeout_s < STATIC_SCENE_READINESS_TIMEOUT_S:
            raise ValueError('STATIC_SYNC_BUDGET_MUST_PRECEDE_READINESS')

        self._world_frame = str(self.get_parameter("world_frame").value)
        self._pickup_id = str(self.get_parameter("pickup_object_id").value)
        self._container_id = ""
        self._place_support_touch = False
        self._synced = False
        self._sync_stopped = False
        self._sync_lock = threading.Lock()

        self._scene = PlanningSceneClient(self, callback_group=group)
        self.create_service(
            SyncStaticScene, "~/sync_static_scene",
            self._handle_sync_static, callback_group=group)
        self.create_service(
            AddSceneBoxV2, "~/add_scene_box_v2",
            self._handle_add_scene_v2, callback_group=group)
        self.create_service(
            RemoveSceneBoxV2, "~/remove_scene_box_v2",
            self._handle_remove_scene_v2, callback_group=group)
        self.create_service(
            SetBool, "~/set_place_support_touch",
            self._handle_place_support, callback_group=group)

        if bool(self.get_parameter("auto_sync").value):
            self._sync_timer = self.create_timer(
                1.0, self._auto_sync_tick, callback_group=group)
        else:
            self._sync_timer = None
        # ST09 F21: identity heartbeat + peer readiness. Request-driven scene
        # mutations (v1 and v2) are gated below; the boot-time auto sync
        # builds the static world this chain itself needs and stays open.
        self.declare_parameter("frame_runtime", False)
        self.declare_parameter("frame_identity_json", "")
        self.declare_parameter("frame_peers", "")
        self._frame_runtime = None
        if bool(self.get_parameter("frame_runtime").value):
            import sys as _sys
            from luggage_description.ros_frame_bindings.runtime import (
                node_runtime_from_params)
            self._frame_runtime = node_runtime_from_params(
                self,
                resolved_config={
                    "scene_tf_config": str(
                        self.get_parameter("scene_tf_config").value or ""),
                    "pickup_object_id": self._pickup_id,
                },
                modules=[(_sys.modules["__main__"], "module", "application")],
                package_names=["luggage_planning"])
        self.get_logger().info("scene_manager ready")

    def _gate_mutation(self, response, request_id="", endpoint=None):
        """Admission for a scene mutation; False fills the refusal."""
        runtime = getattr(self, "_frame_runtime", None)
        if runtime is None:
            return True
        from luggage_description.frame_contracts import ContractError
        try:
            if endpoint is None:
                runtime.authorize_legacy_effect()
            else:
                admission = runtime.admit_request(
                    request_id, endpoint=endpoint)
                runtime.authorize_effect(admission, request_id)
        except ContractError as error:
            response.success = False
            response.message = "%s: %s" % (error.code, error.field)
            return False
        return True

    def _config(self):
        path = str(self.get_parameter("scene_tf_config").value or "")
        return load_scene_tf_config(resolve_scene_tf_config_path(path or None))

    def _auto_sync_tick(self):
        if self._synced or self._sync_stopped:
            return
        ok, message = self._sync_static()
        if ok:
            self._synced = True
            if self._sync_timer is not None:
                self._sync_timer.cancel()
            self.get_logger().info("auto sync_static_scene: %s" % message)
            return
        if static_sync_failure_is_permanent(message):
            self._sync_stopped = True
            if self._sync_timer is not None:
                self._sync_timer.cancel()
            self.get_logger().error(
                "auto sync_static_scene failed closed: %s" % message)
            return
        if message == 'SYNC_STATIC_BUSY':
            return
        self.get_logger().warn(
            "auto sync_static_scene waiting: %s" % message)

    def _handle_sync_static(self, _request, response):
        _gate = getattr(self, "_gate_mutation", None)
        if _gate is not None and not _gate(response):
            return response
        ok, message = self._sync_static()
        response.success = ok
        response.message = message
        if ok:
            self._synced = True
        return response

    def _sync_static(self):
        # Reentrant timer/service calls must not occupy every executor worker
        # while the current sync waits for a reply on that same executor.
        if not self._sync_lock.acquire(blocking=False):
            return False, 'SYNC_STATIC_BUSY'
        try:
            if getattr(self, '_sync_stopped', False):
                return False, 'SYNC_STATIC_WRITE_UNCONFIRMED:automatic resubmission disabled'
            deadline = time.monotonic() + self._sync_timeout_s
            try:
                config = self._config()
                static_boxes = static_workspace_boxes(config)
            except Exception as exc:  # noqa: BLE001
                return False, "scene_tf load failed: %s" % exc
            mesh_override = str(
                self.get_parameter("container_collision_mesh").value or "")
            try:
                mesh_path = require_existing_mesh(
                    mesh_override or container_collision_mesh_path(config))
            except Exception as exc:  # noqa: BLE001
                return False, "container mesh: %s" % exc
            obj_id = container_model_name(config)
            try:
                mesh_msg = load_stl_mesh_msg(
                    mesh_path,
                    max_faces=int(self.get_parameter("mesh_max_faces").value))
            except Exception as exc:  # noqa: BLE001
                return False, "stl load failed: %s" % exc
            self.get_logger().info('STATIC_SYNC ' + json.dumps(dict(
                stage='load_config_and_mesh', elapsed_s=time.monotonic()-(deadline-self._sync_timeout_s),
                remaining_s=max(0.,deadline-time.monotonic()), outcome='loaded')))
            ok, message = sync_static_workspace(self._scene, config, obj_id,
                static_boxes, mesh_msg, mesh_path, self._world_frame, deadline,
                self.get_logger().info)
            if ok:
                self._container_id = obj_id
                self._synced = True
            elif static_sync_failure_is_permanent(message):
                # A missing reply does not mean the write was not executed.
                self._sync_stopped = True
            return ok, message
        finally:
            self._sync_lock.release()

    def _handle_add_scene_v2(self, request, response):
        from luggage_description.scene_tf_config_utils import (
            origin_in_world, resolve_scene_tf_config_path,
        )
        from luggage_planning.atlas.runtime import compute_scene_tf_hash
        from luggage_planning.place.scene_box_v2 import handle_add_scene_box_v2
        _gate = getattr(self, "_gate_mutation", None)
        if _gate is not None and not _gate(
                response, request_id=str(getattr(request, "request_id", "")
                                          or ""),
                endpoint="/scene_manager/add_scene_box_v2"):
            return response
        path = resolve_scene_tf_config_path(
            str(self.get_parameter("scene_tf_config").value or "") or None)
        origin, rpy = origin_in_world(self._config())
        return handle_add_scene_box_v2(
            request, response, self._scene, compute_scene_tf_hash(path),
            origin, rpy)

    def _handle_remove_scene_v2(self, request, response):
        from luggage_planning.place.scene_box_v2 import handle_remove_scene_box_v2
        _gate = getattr(self, "_gate_mutation", None)
        if _gate is not None and not _gate(
                response, request_id=str(getattr(request, "request_id", "")
                                          or ""),
                endpoint="/scene_manager/remove_scene_box_v2"):
            return response
        return handle_remove_scene_box_v2(request, response, self._scene)

    def _support_pairs(self):
        """Seal-contact allowance for the landing surface.

        [G3 wave5 2026-10-15] the slot-named placed-box object channel is
        REMOVED: rigid placed-box geometry comes only from the confirmed
        cargo-map occupancy columns (snapshot-cell-*, inserted by the
        edge builder and the cert composer from the same
        occupancy_boxes_from_surface source). Stacking on a placed box
        needs no v1 support pair here — the certified chain releases
        above the surface (release gap) and the payload attach carries
        the suction-interface touch links.
        """
        pairs = []
        if self._container_id:
            pairs.append((self._pickup_id, self._container_id))
        return pairs

    def _handle_place_support(self, request, response):
        _gate = getattr(self, "_gate_mutation", None)
        if _gate is not None and not _gate(response):
            return response
        allowed = bool(request.data)
        self._place_support_touch = allowed
        pairs = self._support_pairs()
        if not pairs:
            response.success = True
            response.message = "place support touch %s (no pairs)" % (
                "ALLOWED" if allowed else "enforced")
            return response
        ok, message = self._scene.set_acm_pairs(pairs, allowed, verify=True)
        response.success = ok
        response.message = (
            "place support touch %s (%s)"
            % ("ALLOWED" if allowed else "enforced", message))
        return response


def main(argv=None):
    rclpy.init(args=argv)
    node = SceneManagerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.remove_node(node)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
