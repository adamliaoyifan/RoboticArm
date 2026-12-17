#!/usr/bin/env python3
"""Luggage detector: platform-free box estimation from RGB-D data.

ROS 2 port of the noetic luggage_detector_node. Subscribes to the semantic
cargo cloud and the preprocessed raw depth cloud, joins them by exact
acquisition stamp, runs the platform-free top/support estimators
(``luggage_perception.top_support_estimator`` via the gating pipeline in
``luggage_perception.platform_free_pipeline``), and serves
``detect_luggage``.

Platform-free height contract (docs/plans/platform_free_height_eng_todo.md):

- top surface, XY, yaw, width, depth are measured from the cargo cloud;
- height/center-Z are valid (FULL_3D) only when the local support plane
  was measured from the *same* acquisition stamp with settled geometry;
  otherwise the result is TOP_ONLY with height 0 and
  ``HEIGHT_SOURCE_UNAVAILABLE``;
- catalog / spawn WDH never enter this estimate (spawn-only);
- no GT fallback: ``GetCurrentBox``/spawner state never enters the online
  estimate (eval drivers do their own GT comparison).
"""

from __future__ import division

import json
import os
import math
import threading
import time
from collections import OrderedDict

# The estimate worker is single-flight. A 12-thread OpenBLAS team on that
# one frame was the Orin load of about nine cores, on top of YOLO.
for _numeric_thread_env in (
        "OMP_NUM_THREADS",
        "OPENBLAS_NUM_THREADS",
        "MKL_NUM_THREADS",
        "NUMEXPR_NUM_THREADS",
        "VECLIB_MAXIMUM_THREADS",
):
    os.environ.setdefault(_numeric_thread_env, "1")

import numpy as np

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from luggage_perception.local_pickup import pickup_inputs
from luggage_perception.detector_acquisition import AcquisitionBuffer
from luggage_perception.ros_detector_workers import DetectorWorkers, LatestEstimateQueue
from luggage_perception.ros_detector_session import DetectorSession
from luggage_perception.ros_detector_diagnostics import DetectorDiagnostics
from luggage_perception.ros_detector_measurement import DetectorMeasurement
from luggage_perception.box_top_output import fill_top_message
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)

from geometry_msgs.msg import Point, Pose, Quaternion
from luggage_msgs.msg import (
    DetectedLuggage, DetectionFrame, PoseContractV2, YoloDetections,
)
from luggage_msgs.srv import DetectLuggage
from luggage_perception import ros_message_adapters as adapters
from luggage_perception.frame_boundary_records import (
    contact_boundary, detection_boundary,
)
from luggage_perception.frame_message_adapters import (
    contact_to_message, detection_to_message,
)
from luggage_description.frame_diagnostics import (
    BoundaryContext, BoundaryContractError,
)
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Header
from std_msgs.msg import String
import tf2_ros

from luggage_perception.detection_temporal_gate import (
    SuitcaseViewWait,
    should_retry_estimate,
)
from luggage_perception.declared_size import declared_size
from luggage_perception.detection_frame_join import (
    stamp_key,
)
from luggage_perception.locked_stamp_window import LockedStampWindow
from luggage_perception.stamp_ring_buffer import CameraTimeline
from luggage_perception.platform_free_pipeline import (
    PlatformFreeDetector,
    support_service_fields,
)
from luggage_perception.top_support_estimator import (
    GEOMETRY_FULL_3D,
    GEOMETRY_TOP_ONLY,
    TopSupportConfig,
)
# DYNAMIC-SUCTION ST-1: dynamic instance-derived top surface. The node
# layer owns every ROS/TF interaction; the algorithm modules receive
# plain arrays plus the acquisition-stamp transform matrix.
from luggage_perception.instance_depth_component import (
    ComponentConfig,
)
from luggage_perception.dynamic_top_surface import (
    DynamicTopConfig,
)
# DYNAMIC-SUCTION ST-2: sealable suction-patch candidates. The contact
# model is a versioned hardware config (B0); the evaluator is ROS-free.
from luggage_perception.suction_patch_evaluator import (
    SuctionPatchEvaluator,
)
from luggage_description.pickup_profile import node_pickup


def _cap_loaded_blas(nthreads=1):
    """Apply the numeric-thread cap if BLAS is already resident.

    Environment variables are read when the library loads. A parent that
    imported numpy first would otherwise keep a 12-thread team.
    """
    import ctypes

    for lib in ("libopenblas.so.0", "libopenblas.so", "libblas.so.3"):
        try:
            blas = ctypes.CDLL(lib)
        except OSError:
            continue
        fn = getattr(blas, "openblas_set_num_threads", None)
        if fn is None:
            continue
        fn.argtypes = [ctypes.c_int]
        fn.restype = None
        fn(int(nthreads))
        return


_cap_loaded_blas(1)


class LuggageDetector(DetectorSession, DetectorMeasurement, DetectorDiagnostics, Node):

    def __init__(self, local=None):
        super().__init__("luggage_detector")
        self._group = ReentrantCallbackGroup()
        self._gc_on_epoch = None
        self._gc_post_epoch_deadline = 0.0
        self._scratch_lock = threading.Lock()
        self._scratch_buffers = {}

        from luggage_perception.detector_parameters import declare_detector_parameters
        declare_detector_parameters(self.declare_parameter)

        # DYNAMIC-SUCTION ST-1: scene_tf and the box catalog are not
        # detection inputs. Catalog WDH is spawn-only.
        if str(self.get_parameter("scene_tf_config").value).strip():
            self.get_logger().warning(
                "scene_tf_config is ignored on DetectLuggage "
                "(catalog/scene_tf is spawn-only)")

        self._world_frame = self.get_parameter("world_frame").value
        self._use_semantic = bool(self.get_parameter("use_semantic").value)
        self._cloud_data_frame = self.get_parameter("cloud_data_frame").value
        self._voxel_size = float(self.get_parameter("voxel_size").value)
        self._estimate_retry_count = max(
            0, int(self.get_parameter("estimate_retry_count").value))
        self._estimate_retry_period = max(
            0.0, float(self.get_parameter("estimate_retry_period_sec").value))
        self._suitcase_update_timeout = max(
            0.0, float(self.get_parameter("suitcase_update_timeout_sec").value))
        self._view_wait = SuitcaseViewWait(
            update_mad=float(self.get_parameter("suitcase_update_mad").value),
            stable_mad=float(self.get_parameter("suitcase_stable_mad").value),
            stable_frames=int(self.get_parameter("suitcase_stable_frames").value),
        )
        self._view_lock = threading.Lock()
        self._latest_rgb = None
        self._timing = {}
        self._roi_margin = float(self.get_parameter("roi_margin").value)
        self._cloud_max_age = float(self.get_parameter("cloud_max_age_sec").value)
        self._min_points = int(self.get_parameter("min_points").value)
        self._min_confidence = float(self.get_parameter("min_confidence").value)

        # Platform-free geometry pipeline (E2). Default crop is the YOLO
        # RGB bbox projected through depth (semantic cargo cloud). A
        # scene_tf pickup square is optional sim/eval geometry, not the
        # site detect ROI. ST-1: crop windows never derive from scene_tf
        # anymore — crop_to_workspace without an explicit center fails
        # closed at startup instead of silently importing pickup geometry.
        def _ws_param(name):
            try:
                return list(self.get_parameter(name).value or [])
            except ParameterUninitializedException:
                return []
        crop_ws = bool(self.get_parameter("crop_to_workspace").value)
        ws_center = _ws_param("workspace_center_xy")
        ws_half = _ws_param("workspace_half_extents")
        if crop_ws and not ws_center:
            raise RuntimeError(
                "DETECT_CONFIG_WORKSPACE_CENTER_REQUIRED: "
                "crop_to_workspace=true requires an explicit "
                "workspace_center_xy parameter (scene_tf pickup_source "
                "is no longer a detection input)")
        if not ws_center:
            ws_center = [0.0, 0.0]
        if not ws_half:
            ws_half = [self._roi_margin, self._roi_margin]
        platform_z_raw = str(self.get_parameter("platform_z").value).strip()
        try:
            self._platform_z = (
                float(platform_z_raw) if platform_z_raw else None)
        except ValueError:
            self._platform_z = None
        self._support_mode = str(self.get_parameter("support_mode").value)
        self._pipeline = PlatformFreeDetector(
            config=TopSupportConfig(
                workspace_center_xy=ws_center,
                workspace_half_extents=ws_half,
                crop_to_workspace=crop_ws,
                min_luggage_height=float(
                    self.get_parameter("min_luggage_height").value),
                max_luggage_height=float(
                    self.get_parameter("max_luggage_height").value),
                voxel_size=self._voxel_size,
                min_top_points=self._min_points,
                support_inner_margin=float(
                    self.get_parameter("support_inner_margin").value),
                support_outer_margin=float(
                    self.get_parameter("support_outer_margin").value),
                min_support_points=int(
                    self.get_parameter("min_support_points").value),
                ransac_dist_thresh=float(
                    self.get_parameter("ransac_dist_thresh").value),
                normal_tolerance_deg=float(
                    self.get_parameter("normal_tolerance_deg").value),
                min_support_sides=int(
                    self.get_parameter("min_support_sides").value),
            ),
            support_mode=self._support_mode,
            stability_window=int(
                self.get_parameter("stability_window").value),
            stability_max_z_spread=float(
                self.get_parameter("stability_max_z_spread").value),
        )
        self._top_surface_mode = str(
            self.get_parameter("top_surface_mode").value)
        if self._top_surface_mode not in ("legacy", "dynamic"):
            raise RuntimeError(
                "top_surface_mode must be 'legacy' or 'dynamic', got %r"
                % (self._top_surface_mode,))
        self._use_instance_mask = bool(
            self.get_parameter("use_instance_mask").value)
        self._component_config = ComponentConfig()
        self._dynamic_config = DynamicTopConfig()
        # Algorithm default is 8 deg. Real D555 tops are rejected by that
        # gate; the live node accepts planes within 20 deg of +Z.
        self._dynamic_config.normal_tol_deg = 20.0
        # ST-2 B0: a dynamic-mode node requires a readable, versioned
        # contact model at startup (missing/malformed/oversized geometry
        # fails startup); the absolute path and SHA-256 are logged once.
        self._suction_evaluator = None
        self._last_suction_eval = None
        self._publish_observed_suction_domain = bool(
            self.declare_parameter('publish_suction_top_domain', False).value)
        self._preview = None
        self._pickup_profile = node_pickup(self, detector=True)
        if self._pickup_profile.scene in ("g4", "g10") and self._top_surface_mode != "dynamic":
            raise ValueError("PREVIEW_REQUIRES_DYNAMIC_TOP")
        if self._pickup_profile.camera is not None:
            from luggage_perception.pickup_preview import PickupPreview
            if (not self._publish_observed_suction_domain or self._support_mode != "auto"
                    or self._top_surface_mode != "dynamic" or not self._use_semantic):
                raise ValueError("G10_REQUIRES_MEASURED_PICKUP")
            footprint = self.declare_parameter("preview_uld_size_xy", [0., 0.]).value
            self._preview = PickupPreview(self._pickup_profile.camera, uld_size_xy=footprint)
            self._identity_pub = self.create_publisher(String, "/luggage/pickup_identity", 10)
        self._suction_top_domain_pub = None
        self._directed_suction_service = None
        # Eval fixture only (privilege boundary exception 5); None on the online path.
        self._declared_size = None
        if bool(self.declare_parameter('eval_declared_size', False).value):
            from luggage_perception.declared_size import DeclaredSizeGroundTruth
            self._declared_size = DeclaredSizeGroundTruth()
        self._declared_size_logged = 0
        self._last_declared_size_reason = ''
        if self._top_surface_mode == "dynamic":
            self._suction_evaluator = SuctionPatchEvaluator(self._pickup_profile.model)
        self._plane_trace = None
        if self.declare_parameter("publish_plane_trace", False).value:
            from luggage_perception.ros_plane_trace import PlaneTrace
            self._plane_trace = PlaneTrace(self, QoSProfile(
                depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._support_stride = max(
            1, int(self.get_parameter("support_depth_stride").value))
        self._last_raw_lookup = {}
        self._frame_lock = threading.RLock()
        self._session = 0
        self._watermark = None
        self._inputs = AcquisitionBuffer(
            max(1, int(self.get_parameter("join_buffer_maxlen").value)),
            max(4, int(self.get_parameter("geometry_status_buffer_maxlen").value)),
            float(self.get_parameter("support_wait_timeout_sec").value),
            need_mask=self._use_instance_mask and self._top_surface_mode == "dynamic",
            need_labels=self._preview is not None)
        self._last_failure_reason = "not_run"
        self._last_tf_error = ""
        self._last_plane_detail = ""
        self._support_gate_by_key = OrderedDict()
        self._last_cloud_stamp_sec = None
        self._last_cloud_age_sec = None
        self._status = {"payload": None}
        self._filter_stats = None
        self._box_epoch_seen = False
        self._box_id = ""
        self._box_generation = 0
        self._auth_reads = []
        self._last_selected_stamp = None
        self._last_selected_stamp_ns = None
        self._frame_window = LockedStampWindow(
            maxlen=max(1, int(self.get_parameter("join_buffer_maxlen").value)))
        self._frame_seq = 0
        self._camera = CameraTimeline()

        # Transient local replaces the ROS 1 latched diagnostics publisher.
        transient = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._diag_pub = self.create_publisher(
            String, "~/diagnostics_json", transient)
        self._stream_stats_pub = self.create_publisher(
            String, self.get_parameter("stream_stats_topic").value, transient)
        self._latest_pub = self.create_publisher(
            String, "/luggage/perception/detection/latest", transient)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        stream_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        topic = (
            self.get_parameter("cargo_cloud_topic").value
            if self._use_semantic
            else self.get_parameter("depth_topic").value
        )
        subscribe = pickup_inputs(self, local)
        # Direct inputs drain in order, separate from reentrant action and TF work.
        inputs_group = self._group if local is None else self.default_callback_group
        subscribe(
            PointCloud2, topic, self._cloud_cb, stream_qos,
            callback_group=inputs_group)
        subscribe(
            YoloDetections, self.get_parameter("yolo_topic").value,
            self._yolo_cb, stream_qos, callback_group=inputs_group)
        # Aligned depth image feeds the local support fit (PF-R9 g2:
        # exact-stamp keyed, 15 entries / 1.0 s, deprojected locally with
        # a deterministic stride — the transported camera cloud is gone).
        # Support depth must not lose frames: BEST_EFFORT drops under load
        # (the same phenomenon B1 measured on raw topics) leave ~17% of
        # cargo joins without their exact-stamp depth (PF-R9 g2 D4).
        support_qos = QoSProfile(
            depth=30, reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST)
        subscribe(
            Image, self.get_parameter("depth_topic").value,
            self._raw_depth_cb, support_qos, callback_group=inputs_group)
        subscribe(
            CameraInfo, self.get_parameter("support_camera_info_topic").value,
            self._support_info_cb, stream_qos, callback_group=inputs_group)
        if self._use_instance_mask:
            # Pixel instance masks (SAM2-class backends) join the dynamic
            # top path by the exact acquisition stamp, same contract as the
            # depth buffer.
            subscribe(
                Image, self.get_parameter("instance_mask_topic").value,
                self._instance_mask_cb, support_qos,
                callback_group=inputs_group)
        # The preview also needs this same-stamp mask for cargo and arm exclusion.
        subscribe(
            Image, "/luggage/semantic/mask",
            self._label_mask_cb, stream_qos, callback_group=inputs_group)
        self._top_pub = None
        if self.declare_parameter("publish_box_top", False).value:
            from luggage_msgs.msg import BoxTopEstimate
            self._top_pub = self.create_publisher(
                BoxTopEstimate, "/luggage/perception/box_top", stream_qos)
        self._frame_pub = self.create_publisher(
            DetectionFrame,
            self.get_parameter("detection_frame_topic").value,
            stream_qos)
        if self._publish_observed_suction_domain:
            from luggage_msgs.msg import SuctionTopDomainV2
            from luggage_msgs.srv import EvaluateDirectedSuctionV2
            from luggage_perception.directed_suction_service import DirectedSuctionService
            self._suction_top_domain_pub = self.create_publisher(
                SuctionTopDomainV2, '/luggage/suction_top_domain_v2', stream_qos)
            self._directed_suction_service = DirectedSuctionService()
            self._directed_suction_ros_service = self.create_service(EvaluateDirectedSuctionV2,
                '/luggage/evaluate_directed_suction_v2', self._directed_suction_service.handle,
                callback_group=self._group)
            from luggage_perception.frozen_suction_service import register_frozen_suction_services
            self._frozen_suction_service = register_frozen_suction_services(self,
                context_provider=self._current_directed_suction_context,
                context_lookup=self._current_directed_suction_context,
                model_provider=lambda:self._suction_evaluator.contact_model,
                on_retained=self._capture_selected_suction_input)
            from luggage_msgs.srv import GetPickupViewEvidenceV2
            from luggage_perception.pickup_view_service import PickupViewService
            self._pickup_view_service=PickupViewService(
                context_lookup=self._current_directed_suction_context,
                frozen_context_lookup=self._frozen_suction_service.pickup_context,
                on_read=self._capture_selected_suction_input)
            self._pickup_view_ros_service=self.create_service(GetPickupViewEvidenceV2,
                '/luggage/get_pickup_view_evidence_v2',self._pickup_view_service.get,
                callback_group=self._group)
        # ST03: v2 pose-contract publishers exist only when an explicit
        # scene revision enables the boundary; a rejected conversion warns
        # with its diagnostic and never disturbs the v1 stream.
        self._frame_scene_revision = str(
            self.get_parameter("frame_scene_revision").value or "")
        self._detection_v2_pub = None
        self._suction_v2_pub = None
        if self._frame_scene_revision:
            self._detection_v2_pub = self.create_publisher(
                PoseContractV2,
                self.get_parameter("detection_v2_topic").value, stream_qos)
            self._suction_v2_pub = self.create_publisher(
                PoseContractV2,
                self.get_parameter("suction_candidates_v2_topic").value,
                stream_qos)
        # Hands the newest parked pair to the estimate worker. Geometry
        # does not run in this timer. Default (mutually exclusive) group
        # so the handoff itself cannot re-enter.
        self.create_timer(0.005, self._emit_ready_joins)
        self.get_logger().info("luggage_detector subscribing to %s" % topic)

        image_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST)
        subscribe(
            Image, self.get_parameter("color_topic").value,
            self._rgb_cb, image_qos, callback_group=inputs_group)
        self.create_subscription(
            String, self.get_parameter("current_box_topic").value,
            self._on_current_box, transient, callback_group=self._group)
        from luggage_msgs.msg import VacuumState
        self._geometry_payload_attached = False
        self.create_subscription(VacuumState,'/vacuum/state',self._on_geometry_vacuum,
                                 transient,callback_group=self._group)
        if self._declared_size is not None:
            from luggage_perception.declared_size import TOPIC
            self.create_subscription(String, TOPIC, self._on_declared_size,
                                     transient, callback_group=self._group)
            self.get_logger().warning(
                'luggage_detector: eval_declared_size=true: detections carry the '
                'spawner declared size (privileged ground truth; eval fixture only)')
        self.create_subscription(
            String, self.get_parameter("preprocessor_status_topic").value,
            self._on_status, transient, callback_group=self._group)
        self.create_subscription(
            String, self.get_parameter("filter_stats_topic").value,
            self._on_filter_stats, transient, callback_group=self._group)

        self._observations = None
        mode = self.declare_parameter("pickup_mode", "continuous").value
        if mode not in ("continuous", "request", "event"):
            raise ValueError("pickup_mode must be continuous, request or event")
        if mode != "continuous":
            from luggage_perception.ros_pickup_observation import PickupObservationServer
            self._observations = PickupObservationServer(
                self, self._group,
                lambda: (self._box_id, self._box_generation, self._camera.epoch, self._session),
                event_driven=mode == "event")
        # Local producers record before bounded mailboxes can drop a reference.
        self._pickup_evidence = self.pickup_evidence if local is None else None
        if self.pickup_evidence:
            from sensor_msgs.msg import JointState
            from tf2_msgs.msg import TFMessage
            capture = self.pickup_evidence
            if local is None:
                subscribe(CameraInfo, "/luggage/preprocessed/camera/color/camera_info",
                          lambda msg: capture.note("rgb_info", msg), stream_qos)
            self.create_subscription(JointState, "/joint_states",
                                     lambda msg: capture.note("joints", msg), stream_qos)
            self.create_subscription(TFMessage, "/tf",
                                     lambda msg: capture.note("tf", msg), stream_qos)
        self.create_service(
            DetectLuggage, "/luggage_detector/detect_luggage",
            self._observations.detect if self._observations else self.handle_detect,
            callback_group=self._group)
        if not self._use_semantic:
            # PF-R2 fail-closed: an unsegmented raw depth cloud is not a
            # luggage observation. The node stays up (motion/vacuum
            # workflows keep their infrastructure) but every detection
            # fails with DETECT_CARGO_SEGMENTATION_REQUIRED until the
            # semantic chain is enabled.
            self.get_logger().error(
                "luggage_detector: use_semantic=false rejects ALL "
                "detections with DETECT_CARGO_SEGMENTATION_REQUIRED "
                "(support_mode=%s): raw depth is not segmented cargo; "
                "launch with use_semantic:=true"
                % self._support_mode)
        self._stopping = False
        self._config_digest = self._pickup_profile.perception_sha256
        async_suction = self.declare_parameter("async_suction", False).value
        if async_suction and (self._top_pub is None or self._top_surface_mode != "dynamic"
                              or not self._use_semantic):
            raise ValueError("async_suction requires publish_box_top and dynamic semantic geometry")
        self._workers = DetectorWorkers(
            prepare=self._prepare_and_publish, finish=self._emit_joined,
            error=self._estimate_error, retain=self._retain_measured_estimate,
            trace=self._plane_trace, debug=bool(os.environ.get("ELFIN_SUPPORT_CAPTURE")),
            async_suction=async_suction)
        self.get_logger().info(
            "luggage_detector ready (platform-free, semantic=%s, "
            "support_mode=%s, platform_z=%s, crop_to_workspace=%s, "
            "retries=%d period=%.2fs suitcase_wait=%.1fs, "
            "estimate=single-flight)"
            % (self._use_semantic, self._support_mode,
               ("%.3f" % self._platform_z) if self._platform_z is not None
               else "omitted",
               crop_ws,
               self._estimate_retry_count,
               self._estimate_retry_period, self._suitcase_update_timeout))

    @property
    def pickup_evidence(self):
        return self._observations.evidence if self._observations else None

    def destroy_node(self):
        with self._frame_lock:
            self._stopping = True
        try:
            self._workers.close()
        finally:
            if self._observations:
                self._observations.destroy()
            super().destroy_node()

    def _estimate_error(self, exc):
        self.get_logger().error("luggage_detector estimate failed: %s" % exc)

    def _publish_top(self, cloud, yolo, acquisition, epoch):
        if self._top_pub is None or not self._current_instance(yolo) or getattr(self, "_stopping", False):
            return
        if self._observations and not self._observations.accepts(
                yolo, adapters.stamp_key_ns(cloud.header.stamp)):
            return
        from luggage_msgs.msg import BoxTopEstimate
        message = fill_top_message(BoxTopEstimate(), yolo, cloud.header,
                                   self._world_frame, acquisition, self._min_confidence)
        if epoch == self._camera.epoch and self._current_instance(yolo):
            self._top_pub.publish(message)

    def _empty_yolo_for_cloud(self, cloud_msg):
        msg = YoloDetections()
        msg.header = cloud_msg.header
        msg.generation = int(self._box_generation)
        msg.instance_id = str(self._box_id)
        return msg

    def _on_geometry_vacuum(self, message):
        # The stationary pickup premise ends at suction. Carry observations
        # cannot be accumulated with pre-pick world positions of the same box.
        active=bool(message.attached or message.vacuum_on)
        if active != self._geometry_payload_attached and hasattr(self,'_body_geometry_window'):
            self._body_geometry_window.reset()
        self._geometry_payload_attached=active

    def _on_declared_size(self, message):
        try:
            self._declared_size.on_ground_truth(message)
        except (TypeError, ValueError) as error:
            # Keep the previous truth: it is stale for the next box and refused.
            self._warn_throttled('declared-size ground truth unreadable: %s' % error)

    def _declared_detection(self, msg):
        """Eval fixture: carry the spawner's declared size, or detect nothing."""
        fixture = self._declared_size
        if fixture is None or not msg.height_valid:
            return msg
        payload, reason = fixture.current()
        if payload is None:
            self._last_declared_size_reason = reason
            self._warn_throttled('declared-size fixture refused a detection: %s' % reason)
            return None
        try:
            declared, receipt = declared_size(msg, payload)
        except ValueError as error:
            self._last_declared_size_reason = str(error)
            self._warn_throttled('declared-size fixture refused a detection: %s' % error)
            return None
        if fixture.count != self._declared_size_logged:
            self._declared_size_logged = fixture.count
            self.get_logger().info('declared-size fixture applied: ' + json.dumps(dict(
                receipt, ground_truth_messages=fixture.count), sort_keys=True))
        return declared

    def _current_directed_suction_context(self, domain_sha256=''):
        context = self._directed_suction_service.context_snapshot(domain_sha256)
        if (context is not None and getattr(self,'_box_epoch_seen',False)
                and (context.domain.generation != int(self._box_generation)
                     or context.domain.instance_id != str(self._box_id))):
            return None
        return context

    def _on_filter_stats(self, msg):
        if not msg.data:
            return
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if isinstance(data, dict):
            self._filter_stats = data

    def _on_status(self, msg):
        with self._frame_lock:
            self._status["payload"] = msg.data
            # PF-R3: buffer the payload by its stamped acquisition.
            # Unparseable JSON is stored as the raw string so the gate
            # reports status_malformed rather than status_missing.
            if msg.data:
                try:
                    payload = json.loads(msg.data)
                except (TypeError, ValueError):
                    payload = msg.data  # non-dict -> status_malformed
            else:
                payload = None
            self._inputs.geometry.update(payload)

    def _status_data(self):
        payload = self._status.get("payload")
        if not payload:
            return None
        try:
            data = json.loads(payload)
        except (TypeError, ValueError):
            return None
        return data if isinstance(data, dict) else None

    def _instance_gate_reason(self):
        """None when DetectLuggage may run. Skip when no current_box (real robot)."""
        if not self._use_semantic or not self._box_epoch_seen:
            return None
        if not self._box_id:
            return "DETECT_STALE_INSTANCE"
        stats = self._filter_stats
        if not stats:
            return "DETECT_STALE_INSTANCE"
        try:
            gen = int(stats.get("generation") or 0)
            raw = stats.get("last_cargo_n_points")
            if raw is None:
                raw = stats.get("n_points", 0)
            n_points = int(raw if raw is not None else 0)
        except (TypeError, ValueError):
            return "DETECT_STALE_INSTANCE"
        if gen != int(self._box_generation):
            return "DETECT_STALE_INSTANCE"
        if n_points <= 0:
            return "DETECT_NO_CLOUD"
        return None

    def _wait_instance_ready(self):
        """Block until tracker generation matches current_box, or timeout."""
        if not self._use_semantic or not self._box_epoch_seen:
            return True
        timeout = max(
            0.5,
            (1.0 + float(self._estimate_retry_count))
            * float(self._estimate_retry_period))
        deadline = time.time() + timeout
        while time.time() < deadline:
            reason = self._instance_gate_reason()
            if reason is None:
                return True
            self._last_failure_reason = reason
            time.sleep(0.02)
        if self._instance_gate_reason() is None:
            return True
        return False

    def _wait_suitcase_view(self):
        """Block until RGB leaves the pre-spawn view, or timeout.

        Returns True when detect may run. Timeout is a hard miss: the pixels
        are still the previous suitcase, so GT fallback would hide that.
        """
        if self._suitcase_update_timeout <= 0.0:
            return True
        with self._view_lock:
            if not self._view_wait.pending:
                return True
            if self._latest_rgb is None:
                # Raw-depth launches may have no preprocessor RGB.
                return True
        deadline = time.time() + self._suitcase_update_timeout
        while time.time() < deadline:
            with self._view_lock:
                rgb = self._latest_rgb
                self._view_wait.set_baseline_if_missing(rgb)
                ready = self._view_wait.observe(rgb)
            if ready:
                latest = self._frame_window.latest_ns()
                prev = latest[0] if latest is not None else None
                remaining = deadline - time.time()
                self._wait_newer_frame(prev, max(0.0, min(0.5, remaining)))
                return True
            time.sleep(0.02)
        return False

    def _remember_support_gate(self, stamp, gate):
        key = stamp_key(stamp)
        self._support_gate_by_key[key] = str(gate or "")
        self._support_gate_by_key.move_to_end(key)
        while len(self._support_gate_by_key) > 32:
            self._support_gate_by_key.popitem(last=False)

    def _acquisition_unsettled(self, stamp):
        return (
            self._support_gate_by_key.get(stamp_key(stamp))
            == "geometry_not_settled")

    def _warn_throttled(self, msg):
        # Replaces rospy.logwarn_throttle; 5 s window on the node clock.
        now = self.get_clock().now().nanoseconds
        last = getattr(self, "_last_warn_ns", 0)
        if now - last > 5e9:
            self.get_logger().warning(msg)
            self._last_warn_ns = now

    def _detected_from_result(self, result, cloud_msg, confidence):
        """Build a DetectedLuggage honoring the E0 validity contract.

        - ``top_surface_pose.z`` is the measured pickup contact Z;
        - ``pose.position.z``/``height`` are measurements only when
          ``height_valid`` (else pose.z falls back to the top Z and
          height stays 0);
        - ``header`` carries the acquisition stamp/frame.
        """
        box = result.box
        top = box.top
        height_valid = bool(result.height_valid)
        # [ST09-I G2 instrumentation] the support-fit verdict must be
        # observable from the service boundary: G2 run3 failed
        # DETECT_FULL_GEOMETRY_REQUIRED with no recorded distinction
        # between an exact-stamp raw-depth join miss, an unobservable
        # support, and an unstable side coverage — one physical run was
        # burned guessing. The response message carries it into the
        # driver's trial evidence verbatim.
        service_fields = support_service_fields(result)
        self._last_support_diag = {
            "reason": service_fields["reason"],
            "gate": service_fields["gate"],
            "side_coverage": service_fields["side_coverage"],
            "raw_lookup": str(
                (getattr(self, "_last_raw_lookup", None) or {}).get(
                    "raw_lookup_status", "n/a")),
        }
        if height_valid and box.center_xyz is not None:
            center_z = float(box.center_xyz[2])
        else:
            center_z = float(top.top_z)
        msg = DetectedLuggage()
        msg.id = "detected_box"
        msg.width = float(box.width)
        msg.depth = float(box.depth)
        msg.height = float(box.height)
        msg.yaw_valid = bool(top.yaw_valid)
        msg.aspect_ratio = float(top.aspect_ratio)
        msg.pose = Pose(
            position=Point(
                x=float(top.center_xy[0]),
                y=float(top.center_xy[1]),
                z=center_z,
            ),
            orientation=Quaternion(
                z=float(math.sin(top.yaw * 0.5)),
                w=float(math.cos(top.yaw * 0.5)),
            ),
        )
        msg.header = Header(
            stamp=cloud_msg.header.stamp, frame_id=self._world_frame)
        msg.top_surface_pose = Pose(
            position=Point(
                x=float(top.center_xy[0]),
                y=float(top.center_xy[1]),
                z=float(top.top_z),
            ),
            orientation=Quaternion(
                z=float(math.sin(top.yaw * 0.5)),
                w=float(math.cos(top.yaw * 0.5)),
            ),
        )
        msg.top_surface_valid = True
        msg.top_surface_confidence = float(confidence)
        msg.height_valid = height_valid
        msg.height_confidence = float(
            result.support.confidence if (
                height_valid and result.support is not None) else 0.0)
        msg.height_source = int(result.height_source)
        # ST-2: ranked sealable candidates share this observation's stamp
        # and frame; planning layers must reject any candidate whose own
        # identity differs (SUCTION_CANDIDATE_IDENTITY_MISMATCH).
        suction = getattr(self, "_last_suction_eval", None)
        if suction is not None and suction.ok:
            msg.suction_candidates = [
                adapters.suction_candidate_msg_from_record(
                    record, cloud_msg.header.stamp, self._world_frame)
                for record in suction.accepted]
        if height_valid and not getattr(self,'_geometry_payload_attached',False):
            from luggage_perception.geometry_window import StationaryGeometryWindow
            if not hasattr(self, '_body_geometry_window'):
                self._body_geometry_window = StationaryGeometryWindow()
            identity = (str(self._box_id), int(self._box_generation))
            estimate = self._body_geometry_window.observe(
                identity,
                int(msg.header.stamp.sec)*1_000_000_000+int(msg.header.stamp.nanosec),
                (msg.pose.position.x,msg.pose.position.y,msg.pose.position.z),
                float(top.yaw),(msg.width,msg.depth,msg.height))
            self._support_capture.record_window(
                identity, msg, top.yaw, estimate, self._pipeline, self._warn_throttled)
            msg.width,msg.depth,msg.height = estimate.dimensions
            msg.pose.position.x,msg.pose.position.y,msg.pose.position.z = estimate.center
            self._timing['body_geometry_window'] = estimate.diagnostic()
        return self._declared_detection(msg)

    def _make_detection_frame(self, yolo_msg, cloud_msg, fields, box,
                              support):
        msg = DetectionFrame()
        msg.header.stamp = cloud_msg.header.stamp
        msg.header.frame_id = self._world_frame
        msg.yolo_optical_frame = (
            yolo_msg.header.frame_id or cloud_msg.header.frame_id)
        with self._frame_lock:
            msg.frame_seq = self._frame_seq
            self._frame_seq += 1
        msg.generation = int(yolo_msg.generation)
        msg.instance_id = str(yolo_msg.instance_id)
        msg.yolo = list(yolo_msg.detections)
        msg.pca_valid = bool(fields["pca_valid"])
        msg.pca_reason = str(fields["pca_reason"])
        msg.pca_source = str(fields["pca_source"])
        msg.pca_confidence = float(fields["pca_confidence"])
        msg.n_cargo_points = int(fields["n_cargo_points"])
        cx, cy, cz = fields["centroid"]
        msg.centroid = Point(x=float(cx), y=float(cy), z=float(cz))
        # --- Support diagnostics (E0 contract) ---
        msg.support_valid = bool(support["support_valid"])
        msg.support_reason = str(support["support_reason"])
        msg.support_z = float(support["support_z"])
        msg.support_confidence = float(support["support_confidence"])
        msg.support_residual = float(support["support_residual"])
        msg.support_side_coverage = float(support["support_side_coverage"])
        msg.support_inliers = int(support["support_inliers"])
        if hasattr(msg, "support_sample_admitted"):
            msg.support_sample_admitted = bool(
                support.get("support_sample_admitted"))
            msg.support_window_count = int(
                support.get("support_window_count") or 0)
            msg.support_window_size = int(
                support.get("support_window_size") or 5)
        msg.geometry_level = int(
            GEOMETRY_FULL_3D if (
                box is not None and box.height_valid)
            else GEOMETRY_TOP_ONLY)
        if box is not None and fields["pca_valid"]:
            msg.box = box
        return msg

    def _capture_consumed(self, inputs, fields, n_det, inst_px, ambiguous):
        yolo_msg, cloud_msg, cloud_key = inputs.yolo, inputs.cloud, inputs.key
        from luggage_perception.detector_frame_capture import DetectorFrameCapture
        try:
            if not hasattr(self, '_consumed_frame_capture'):
                self._consumed_frame_capture = DetectorFrameCapture(self._warn_throttled)
            capture = self._consumed_frame_capture
            if cloud_key is None or not capture.enabled():
                return
            rgb = None if inputs.rgb is None else np.array(inputs.rgb.array(), copy=True)
            capture.record(yolo_msg=yolo_msg, cloud_msg=cloud_msg, cloud_key=cloud_key,
                fields=fields, n_det=n_det, inst_px=inst_px, ambiguous=ambiguous,
                box_id=inputs.instance_id, inst_msg=inputs.mask, depth_msg=inputs.depth,
                label_msg=inputs.labels, rgb=rgb, intr=inputs.intrinsics)
        except Exception as error:
            self._warn_throttled('frame capture failed: %s' % error)

    def _emit_joined(self, inputs, prepared=None):
        if not self._current(inputs):
            return
        measured = self._measure(inputs, prepared)
        if measured is None:
            return
        with self._frame_lock:
            if not self._current(inputs):
                return
            self._remember_support_gate(inputs.cloud.header.stamp, inputs.geometry[1])
            self._publish_measurement(inputs, *measured)

    def _publish_measurement(self, inputs, fields, box, support):
        observations = self._observations
        yolo_msg, cloud_msg = inputs.yolo, inputs.cloud
        from luggage_perception.target_association import (
            association_inputs_aligned, target_association_ambiguous)
        cloud_key = stamp_key(cloud_msg.header.stamp)
        yolo_key = stamp_key(getattr(yolo_msg.header, "stamp", None))
        # The size on this frame is the PCA of this cloud. The detection
        # count is this joined message, never a later statistics sample.
        # The instance lookup is this cloud stamp; a mask at another stamp
        # stays out of the buffer read.
        aligned = association_inputs_aligned(yolo_key, cloud_key, cloud_key)
        n_det = (len(getattr(yolo_msg, "detections", None) or ())
                 if aligned else None)
        mask = adapters.mono16_array_from_msg(inputs.mask) if inputs.mask is not None else None
        inst_px = int(np.count_nonzero(mask)) if mask is not None else None
        if target_association_ambiguous(
                n_det, inst_px, stamps_aligned=aligned):
            fields = dict(fields)
            fields["pca_reason"] = "DETECT_TARGET_ASSOCIATION_AMBIGUOUS"
        if not fields["pca_valid"]:
            reason = fields["pca_reason"]
            if reason in (
                    "DETECT_CLOUD_DECODE_FAILED",
                    "DETECT_TF_FAILED",
                    "DETECT_TOO_FEW_POINTS"):
                self._warn_throttled(self._format_stream_warning(
                    reason, fields["n_cargo_points"]))
        frame = self._make_detection_frame(
            yolo_msg, cloud_msg, fields, box, support)
        self._frame_pub.publish(frame)
        if getattr(self, "_plane_trace", None):
            self._plane_trace("published" if frame.pca_valid else "geometry_rejected",
                              yolo_msg, frame.pca_reason)
        domain = self._publish_suction_top_domain(frame)
        if observations:
            observations.observe(frame, lambda item: self._pickup_rejection(item, domain, inputs.rgb),
                                 domain=domain)
        self._frame_window.push_ns(
            adapters.stamp_key_ns(cloud_msg.header.stamp), frame)
        self._publish_frame_contracts_v2(frame, cloud_msg)
        self._publish_stream_stats(frame, fields, support, yolo_msg, cloud_msg)
        self._capture_consumed(
            inputs, fields, n_det, inst_px,
            target_association_ambiguous(
                n_det, inst_px, stamps_aligned=aligned))

    def _publish_suction_top_domain(self, frame):
        """Publish strict observed support beside this exact detection frame."""
        publisher = getattr(self, '_suction_top_domain_pub', None)
        if publisher is None:
            return
        from luggage_msgs.msg import SuctionTopDomainV2
        from luggage_perception.ros_suction_domain import (
            observed_domain_for_detection, domain_to_message, acquisition_metadata_from_message,
        )
        output = SuctionTopDomainV2()
        output.header = frame.header
        output.box_id = frame.box.id
        output.instance_id, output.generation = frame.instance_id, int(frame.generation)
        model = getattr(getattr(self, '_suction_evaluator', None), 'contact_model', None)
        if model is not None:
            output.contact_model_version = model.model_version
            output.contact_model_hash = model.identity_hash
        output.reason = 'OBSERVED_TOP_DOMAIN_UNAVAILABLE'
        service = getattr(self, '_directed_suction_service', None)
        try:
            evaluation = getattr(self, '_last_suction_eval', None)
            if (not frame.pca_valid or frame.box.header != frame.header or evaluation is None
                    or evaluation.instance_id != frame.instance_id
                    or evaluation.generation != frame.generation):
                raise ValueError('frame/evaluation acquisition identity mismatch')
            output = domain_to_message(observed_domain_for_detection(frame.box, evaluation))
            if service is not None:
                context_started = time.monotonic()
                context = self._suction_evaluator.directed_quality_context(frame.box)
                timing = getattr(self, '_timing', None)
                if timing is not None:
                    timing['suction_directed_context_ms'] = (time.monotonic()-context_started)*1000.
                if context.domain_sha256 != output.domain_sha256:
                    raise ValueError('published domain and quality samples disagree')
                service.replace_context(context)
        except (TypeError, ValueError) as error:
            # Publish this frame's invalid result; never silently reuse the
            # previous frame or turn fitted box dimensions into support.
            output.valid = False
            output.support = []
            output.domain_sha256 = ''
            output.reason = 'OBSERVED_TOP_DOMAIN_UNAVAILABLE:'+str(error)
            if service is not None:
                service.unavailable_acquisition(**acquisition_metadata_from_message(output),
                    reason=output.reason)
        # The last published immutable acquisition stays available during sample
        # construction. Replace it only with a complete matching acquisition or
        # the explicit invalid result above; never expose an unpublished gap.
        publisher.publish(output)
        return output

    def _pickup_rejection(self, frame, domain, rgb):
        if self._suitcase_update_timeout > 0:
            with self._view_lock:
                if rgb is None or not self._view_wait.observe(rgb.array()):
                    return "DETECT_SUITCASE_NOT_UPDATED"
        reason = self._instance_gate_reason()
        if reason:
            return reason
        detected, confidence = self._frame_to_detect(frame)
        if detected is None:
            return self._last_failure_reason
        if self._top_surface_mode == "dynamic":
            if not detected.top_surface_valid:
                return "DETECT_INVALID_TOP"
            if not detected.suction_candidates:
                return "DETECT_NO_SEALABLE_PATCH"
        if self._publish_observed_suction_domain:
            if not detected.height_valid or detected.height_source != detected.HEIGHT_SOURCE_MEASURED_SUPPORT:
                return "DETECT_SUPPORT_UNOBSERVABLE"
            if domain is None or not domain.valid or domain.header != detected.header:
                return "DETECT_DOMAIN_UNAVAILABLE"
        self._report_read("perception", True, confidence, "ok", detected)
        return None

    def _publish_frame_contracts_v2(self, frame, cloud_msg):
        """Emit detection/contact v2 records beside the v1 frame (F03/F04).

        Records carry the same acquisition stamp/frame as the v1 message.
        Any contract rejection is a boundary diagnostic plus throttled
        warning; the v1 publication has already happened and is never
        retried or altered here.
        """
        if self._detection_v2_pub is None:
            return
        detected = getattr(frame, "box", None)
        if detected is None:
            return
        stamp_ns = (int(detected.header.stamp.sec) * 1_000_000_000
                    + int(detected.header.stamp.nanosec))
        request_id = "detect-%d" % stamp_ns
        yaw_source = ""
        try:
            # Integer nanoseconds end to end: a float-seconds round-trip
            # at epoch scale cannot carry the measured nanoseconds.
            record, yaw_source = detection_boundary(
                (detected.pose.position.x, detected.pose.position.y,
                 detected.pose.position.z),
                2.0 * math.atan2(detected.pose.orientation.z,
                                 detected.pose.orientation.w),
                stamp_ns, self._frame_scene_revision, request_id,
                frame_id=self._world_frame,
                yaw_valid=bool(detected.yaw_valid),
                fallback_yaw=float(
                    self.get_parameter("frame_yaw_fallback_rad").value))
            context = BoundaryContext(
                "F03", "luggage_detector_node", "v2_detection_subscribers",
                request_id, self._frame_scene_revision, self._world_frame,
                "box_center", "acquisition")
            self._detection_v2_pub.publish(
                detection_to_message(record, context))
            if self._suction_v2_pub is not None:
                for candidate in detected.suction_candidates:
                    candidate_id = str(candidate.candidate_id)
                    contact = contact_boundary(
                        candidate, stamp_ns,
                        self._frame_scene_revision,
                        request_id, frame_id=self._world_frame)
                    candidate_context = BoundaryContext(
                        "F04", "luggage_detector_node",
                        "v2_suction_subscribers", request_id,
                        self._frame_scene_revision, self._world_frame,
                        "surface_contact", "acquisition")
                    self._suction_v2_pub.publish(
                        contact_to_message(contact, candidate_context))
        except BoundaryContractError as error:
            self._warn_throttled(
                "frame contract v2 rejected (%s %s, yaw_source=%s)"
                % (error.code, error.field, yaw_source))
        except Exception as error:  # noqa: BLE001 - never break the v1 stream
            self._warn_throttled("frame contract v2 emit failed: %s" % error)

    def _wait_newer_frame(self, prev_stamp, timeout):
        if timeout <= 0.0:
            return False
        deadline = time.time() + float(timeout)
        while time.time() < deadline:
            time.sleep(0.02)
            hit = self._frame_window.latest_ns()
            if hit is not None and hit[0] != prev_stamp:
                return True
        return False

    def _stamp_age_sec(self, stamp):
        stamp_time = rclpy.time.Time.from_msg(stamp)
        return (self.get_clock().now() - stamp_time).nanoseconds / 1e9

    def _mark_stale_cloud(self, age):
        self._last_cloud_age_sec = float(age)
        self._last_failure_reason = "DETECT_STALE_CLOUD"
        self._warn_throttled(
            "luggage_detector: cloud too old (%.2fs, max %.1fs)"
            % (age, self._cloud_max_age))

    def _failure_message(self, reason=None):
        """Format explicit or latest failure without shadowing either caller."""
        reason = str(reason or self._last_failure_reason or "DETECT_FAILED")
        if reason == "DETECT_STALE_CLOUD" and self._last_cloud_age_sec is not None:
            return "DETECT_STALE_CLOUD (age=%.2fs max=%.1fs)" % (
                self._last_cloud_age_sec, self._cloud_max_age)
        detail = str(getattr(self, "_last_plane_detail", "") or "")
        return "%s: %s" % (reason, detail) if detail else reason

    def _frame_to_detect(self, frame):
        age = self._stamp_age_sec(frame.header.stamp)
        self._last_cloud_stamp_sec = (
            float(frame.header.stamp.sec)
            + 1e-9 * float(frame.header.stamp.nanosec))
        self._last_cloud_age_sec = float(age)
        if age > self._cloud_max_age:
            self._mark_stale_cloud(age)
            return None, 0.0
        if not self._current_instance(frame):
            self._last_failure_reason = "DETECT_STALE_INSTANCE"
            return None, 0.0
        if not frame.pca_valid:
            self._last_failure_reason = str(
                frame.pca_reason or "DETECT_ESTIMATION_FAILED")
            return None, float(frame.pca_confidence)
        if str(frame.pca_reason) == "DETECT_TARGET_ASSOCIATION_AMBIGUOUS":
            # Support may already be ok. This frame is still not a pick.
            # latest() does not walk back to an older row.
            self._last_failure_reason = "DETECT_TARGET_ASSOCIATION_AMBIGUOUS"
            return None, float(frame.pca_confidence)
        if self._acquisition_unsettled(frame.header.stamp):
            self._last_failure_reason = "geometry_not_settled"
            return None, float(frame.pca_confidence)
        self._last_failure_reason = "ok"
        return frame.box, float(frame.pca_confidence)

    def _capture_selected_suction_input(self, domain):
        """Pin the exact acquisition consumed by retention or a named view read."""
        capture = getattr(self, '_suction_input_capture', None)
        if capture is not None:
            try:
                outcome = capture.pin(domain.instance_id, domain.generation, domain.stamp_ns)
                if outcome['status'] not in ('saved', 'already_saved'):
                    self._warn_throttled('selected suction input capture: %s' % outcome['status'])
            except Exception as error:
                self._warn_throttled('selected suction input capture failed: %s' % error)

    def _detect_from_window_with_retries(self):
        from luggage_perception.detection_window_selection import select_latest

        def evaluate(frame, stamp_ns):
            detected, confidence = self._frame_to_detect(frame)
            return detected, confidence, self._last_failure_reason

        selected = select_latest(
            latest=self._frame_window.latest_ns, evaluate=evaluate,
            wait_newer=self._wait_newer_frame, retryable=should_retry_estimate,
            retries=int(self._estimate_retry_count), period=self._estimate_retry_period)
        self._last_selected_stamp_ns = selected.stamp
        self._last_selected_stamp = (
            selected.stamp / 1e9 if selected.stamp is not None else None)
        self._last_failure_reason = selected.reason
        if selected.detected is not None and selected.attempt:
            self.get_logger().info('luggage_detector: window ok on retry %d/%d'
                                   % (selected.attempt, self._estimate_retry_count))
        return selected.detected, selected.confidence

    def _note_auth_read(self, success, reason):
        """Append this DetectLuggage read. Selection stays latest()."""
        self._auth_reads.append({
            "read_ros_stamp": self.get_clock().now().nanoseconds / 1e9,
            "selected_stamp": self._last_selected_stamp,
            "success": bool(success),
            "reason": str(reason),
            "selected_stamp_ns": self._last_selected_stamp_ns,
            "window": self._frame_window_rows(self._last_selected_stamp_ns),
        })
        if len(self._auth_reads) > 16:
            del self._auth_reads[:-16]

    def _report_read(self, source, success, confidence, reason, detected=None):
        self._note_auth_read(success, reason)
        self._publish_diagnostics(source, success, confidence, reason, detected)

    def handle_detect(self, _req, _response):
        response = DetectLuggage.Response()
        session = self._session
        try:
            if not self._wait_suitcase_view():
                self._last_failure_reason = "DETECT_SUITCASE_NOT_UPDATED"
                self._report_read(
                    "perception", False, 0.0, self._last_failure_reason)
                response.luggage = []
                response.success = False
                response.message = self._failure_message()
                self.get_logger().warning(
                    "luggage_detector: suitcase RGB did not update "
                    "within %.1fs" % self._suitcase_update_timeout)
                return response
            if not self._wait_instance_ready():
                reason = self._last_failure_reason or "DETECT_STALE_INSTANCE"
                self._last_failure_reason = reason
                self._report_read(
                    "perception", False, 0.0, self._last_failure_reason)
                response.luggage = []
                response.success = False
                response.message = self._failure_message()
                self.get_logger().warning(
                    "luggage_detector: cargo instance not ready (%s)"
                    % self._last_failure_reason)
                return response
            detected, confidence = self._detect_from_window_with_retries()
            if detected is None and not self._use_semantic:
                self._last_failure_reason = "DETECT_CARGO_SEGMENTATION_REQUIRED"
        except Exception as exc:  # noqa: BLE001 - service boundary
            self.get_logger().error("detect_luggage handler failed: %s" % exc)
            response.luggage = []
            response.success = False
            response.message = "DETECT_HANDLER_ERROR: %s" % exc
            return response

        with self._frame_lock:
            if self._stopping or session != self._session:
                response.success = False
                response.message = "DETECT_STALE_ACQUISITION"
                response.luggage = []
                return response
            if detected is not None:
                if (self._top_surface_mode == "dynamic"
                        and detected.top_surface_valid
                        and not detected.suction_candidates):
                    # ST-2 plan section C: valid box geometry with no
                    # sealable patch never authorizes a pick.
                    self._last_failure_reason = "DETECT_NO_SEALABLE_PATCH"
                    self._report_read(
                        "perception", False, confidence,
                        self._last_failure_reason, detected)
                    response.luggage = [detected]
                    response.success = False
                    response.message = self._failure_message(
                        self._last_failure_reason)
                    self.get_logger().warning(
                        "luggage_detector: %s" % response.message)
                    return response
                if getattr(self, "_preview", None):
                    try:
                        receipt = self._preview.receipt(
                            adapters.stamp_key_ns(detected.header.stamp),
                            str(self._box_id), int(self._box_generation))
                    except ValueError as error:
                        response.success = False
                        response.message = str(error)
                        return response
                    self._identity_pub.publish(String(data=receipt))
                self._report_read(
                    "perception", True, confidence, "ok", detected)
                response.luggage = [detected]
                response.success = True
                # [ST09-I G2 instrumentation] support verdict + raw-depth
                # join status ride the message into the driver's evidence.
                diag = getattr(self, "_last_support_diag", None) or {}
                response.message = (
                    "perception estimate (conf=%.2f, height_valid=%s, "
                    "support=%s, gate=%s, sides=%s, raw=%s)"
                    % (confidence, detected.height_valid,
                       diag.get("reason") or "DETECT_SUPPORT_UNOBSERVABLE",
                       diag.get("gate") or "n/a",
                       diag.get("side_coverage"),
                       diag.get("raw_lookup") or "n/a"))
                return response

            response.message = self._failure_message(self._last_failure_reason)
            self.get_logger().warning(
                "luggage_detector: strict perception failed (%s)"
                % response.message)
            self._report_read(
                "perception", False, confidence, self._last_failure_reason)
            response.luggage = []
            response.success = False
            return response


def _maybe_gc_timer(node):
    """PF-R10 repair: periodic full collection for cyclic garbage.

    Spawn transitions raise bursts of tf2 extrapolation exceptions (gz
    pauses stall the sim clock); each exception traceback pins its
    frames' locals, including the ~0.5 MiB deprojected/transformed
    support arrays, and traceback frames create reference cycles that
    only generational collection can reclaim. At one spawn per ~7 s the
    gen-2 cadence falls behind and RSS ratchets (measured 160-359
    MiB/min during gate4 runs, flat on a static box). A 2 s full
    collect bounds the retained tail; measured cost is ~1-3 ms.
    """
    import gc
    import os
    period = float(os.environ.get(
        "LUGGAGE_DETECTOR_GC_INTERVAL_SEC", "15") or 0)
    if period <= 0:
        return None

    def _collect():
        gc.collect()

    def _collect_trim():
        # Epoch-path collect: also return freed arena tails to the OS so
        # each burst starts from a reclaimed heap. The idle-cadence
        # collect deliberately does NOT trim: trimming mid-stream makes
        # RSS sawtooth by tens of MiB as live pages refault, and the C2
        # slope is measured on that series.
        gc.collect()
        try:
            import ctypes
            ctypes.CDLL("libc.so.6").malloc_trim(0)
        except Exception:
            pass

    return period, _collect, _collect_trim


def _maybe_tracemalloc(node):
    """PF-R10 diagnostic: env-gated allocation tracing.

    LUGGAGE_DETECTOR_TRACEMALLOC=1 starts tracemalloc and logs the top
    allocation sites (diffed against the previous dump) every 15 s, so a
    retention regression can be attributed to a line, not guessed at.
    Off by default; zero effect when unset.
    """
    import os
    if os.environ.get("LUGGAGE_DETECTOR_TRACEMALLOC", "") != "1":
        return None
    import tracemalloc
    tracemalloc.start(10)
    state = {"prev": None}

    def _dump():
        import io
        snap = tracemalloc.take_snapshot()
        have_prev = state["prev"] is not None
        if have_prev:
            top = snap.compare_to(state["prev"], "lineno")[:12]
        else:
            top = snap.statistics("lineno")[:12]
        state["prev"] = snap
        buf = io.StringIO()
        for stat in top:
            frame = stat.traceback[0]
            size = stat.size_diff if have_prev else stat.size
            count = stat.count_diff if have_prev else stat.count
            buf.write("  %+10d B  %7d blks  %s:%d\n" % (
                size, count, frame.filename.split("/")[-1], frame.lineno))
        node.get_logger().info(
            "tracemalloc top (diff):\n%s" % buf.getvalue())

    def _census():
        import collections
        import gc
        import numpy as np
        shapes = collections.defaultdict(lambda: [0, 0])
        for o in gc.get_objects():
            if type(o) is np.ndarray:
                key = (tuple(o.shape), str(o.dtype))
                shapes[key][0] += 1
                shapes[key][1] += o.nbytes
        rows = sorted(shapes.items(), key=lambda kv: -kv[1][1])[:6]
        parts = []
        for (shape, dtype), (count, nbytes) in rows:
            parts.append("%s%s x%d = %.1f MiB" % (
                shape, dtype, count, nbytes / 1048576.0))
        referrers = ""
        big = [
            o for o in gc.get_objects()
            if type(o) is np.ndarray and o.nbytes > 100000]
        if big:
            sample = sorted(big, key=lambda a: -a.nbytes)[0]
            refs = gc.get_referrers(sample)[:6]
            names = []
            for r in refs:
                names.append("%s:%s" % (
                    type(r).__name__,
                    getattr(r, "__name__", "") or (
                        list(r)[:3] if isinstance(r, dict) else "")))
            referrers = " | biggest-array referrers: %s" % names
        node.get_logger().info(
            "ndarray census: %s%s" % ("; ".join(parts), referrers))

    return _dump, _census

    return _dump


def main(argv=None):
    from luggage_perception.standalone_runtime import perception_runtime

    with perception_runtime(argv) as spin:
        node = LuggageDetector()
        gc_timer = _maybe_gc_timer(node)
        node._gc_on_epoch = gc_timer[2] if gc_timer else None
        dump = _maybe_tracemalloc(node)
        executor = MultiThreadedExecutor()
        if gc_timer is not None:
            node.create_timer(gc_timer[0], gc_timer[1])
        if dump is not None:
            _tm_dump, _census = dump
            node.create_timer(15.0, _tm_dump)
            node.create_timer(30.0, _census)
        try:
            spin(node, executor)
        finally:
            node.destroy_node()


if __name__ == "__main__":
    main()
