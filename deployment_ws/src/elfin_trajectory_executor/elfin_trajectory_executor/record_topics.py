"""Recording inputs shared by event windows and continuous capture."""
from dataclasses import dataclass


@dataclass(frozen=True)
class TopicSpec:
    topic_id: str
    name: str
    msg_type: str
    reliability: str
    durability: str = "volatile"
    context: bool = False


def _topic(
    topic_id: str,
    name: str,
    msg_type: str,
    reliability: str,
    durability: str = "volatile",
    context: bool = False,
) -> TopicSpec:
    if reliability not in ("best_effort", "reliable"):
        raise ValueError(reliability)
    if durability not in ("volatile", "transient_local"):
        raise ValueError(durability)
    return TopicSpec(topic_id, name, msg_type, reliability, durability, context)


# Same /livox/lidar name, two message types. A session can keep only one.
CATALOG = (
    _topic("joint_states", "/joint_states", "sensor_msgs/msg/JointState", "reliable"),
    _topic(
        "joint_kinematics",
        "/elfin/joint_kinematics",
        "control_msgs/msg/JointTrajectoryControllerState",
        "reliable",
    ),
    _topic("tcp_pose", "/elfin/tcp_pose", "geometry_msgs/msg/PoseStamped", "reliable"),
    _topic("cps_telemetry", "/elfin/cps_telemetry", "std_msgs/msg/String", "reliable"),
    _topic("cps_rate", "/elfin/cps_rate", "std_msgs/msg/Float64MultiArray", "reliable"),
    _topic("robot_fault", "/elfin/robot_fault", "std_msgs/msg/String", "reliable"),
    _topic("joint_motion", "/elfin/joint_motion", "std_msgs/msg/String", "reliable"),
    _topic("executor_status", "/trajectory_executor/status", "std_msgs/msg/String", "reliable"),
    _topic("executor_events", "/trajectory_executor/events", "std_msgs/msg/String", "reliable"),
    _topic("tf", "/tf", "tf2_msgs/msg/TFMessage", "reliable"),
    _topic("vacuum_io", "/vacuum/io", "std_msgs/msg/String", "reliable"),
    _topic("vacuum_di0", "/vacuum/di0", "std_msgs/msg/Bool", "reliable"),
    _topic("vacuum_do0", "/vacuum/do0", "std_msgs/msg/Bool", "reliable"),
    _topic("vacuum_do1", "/vacuum/do1", "std_msgs/msg/Bool", "reliable"),
    _topic("livox_custom", "/livox/lidar", "livox_ros_driver2/msg/CustomMsg", "best_effort"),
    _topic("livox_imu", "/livox/imu", "sensor_msgs/msg/Imu", "best_effort"),
    _topic(
        "color_compressed",
        "/camera/d555/color/image_raw/compressed",
        "sensor_msgs/msg/CompressedImage",
        "best_effort",
    ),
    _topic(
        "depth_compressed",
        "/camera/d555/aligned_depth_to_color/image_raw/compressed",
        "sensor_msgs/msg/CompressedImage",
        "best_effort",
    ),
    _topic(
        "color_info",
        "/camera/d555/color/camera_info",
        "sensor_msgs/msg/CameraInfo",
        "best_effort",
    ),
    _topic(
        "depth_info",
        "/camera/d555/aligned_depth_to_color/camera_info",
        "sensor_msgs/msg/CameraInfo",
        "best_effort",
    ),
    _topic("camera_imu", "/camera/d555/imu", "sensor_msgs/msg/Imu", "best_effort"),
    _topic("clock_sync", "/clock_sync/master", "std_msgs/msg/String", "reliable"),
    _topic("color_raw", "/camera/d555/color/image_raw", "sensor_msgs/msg/Image", "best_effort"),
    _topic(
        "depth_raw",
        "/camera/d555/aligned_depth_to_color/image_raw",
        "sensor_msgs/msg/Image",
        "best_effort",
    ),
    _topic(
        "yolo",
        "/luggage/semantic/yolo_detections",
        "luggage_msgs/msg/YoloDetections",
        "best_effort",
    ),
    _topic("mask", "/luggage/semantic/mask", "sensor_msgs/msg/Image", "best_effort"),
    _topic(
        "instance_mask",
        "/luggage/semantic/instance_mask",
        "sensor_msgs/msg/Image",
        "best_effort",
    ),
    _topic(
        "preprocessed_status",
        "/luggage/preprocessed/status",
        "std_msgs/msg/String",
        "reliable",
    ),
    _topic("livox_cloud", "/livox/lidar", "sensor_msgs/msg/PointCloud2", "best_effort"),
    _topic(
        "tf_static",
        "/tf_static",
        "tf2_msgs/msg/TFMessage",
        "reliable",
        "transient_local",
        True,
    ),
    _topic("depth_zstd", "/camera/d555/aligned_depth_to_color/image_raw/zstd",
           "sensor_msgs/msg/CompressedImage", "best_effort"),
    _topic("livox_zstd", "/livox/lidar/zstd", "sensor_msgs/msg/CompressedImage", "best_effort"),
    _topic("clock_d555", "/clock_sync/d555", "std_msgs/msg/String", "best_effort"),
    _topic("current_box", "/luggage/current_box", "std_msgs/msg/String", "best_effort"),
    _topic("vacuum_state", "/vacuum/state", "luggage_msgs/msg/VacuumState", "best_effort"),
    _topic("pickup_window", "/luggage/pickup_window", "std_msgs/msg/String", "reliable"),
    _topic("lidar_points", "/luggage/observation/lidar_points", "sensor_msgs/msg/PointCloud2", "best_effort"),
    _topic("lidar_status", "/luggage/observation/lidar_status", "std_msgs/msg/String", "reliable"),
    _topic("self_mask_status", "/luggage/observation/self_mask_status", "std_msgs/msg/String", "reliable"),
    _topic("receipts", "/uld_occ_observer/receipts", "uld_occ_observer/msg/UpdateReceipt", "reliable"),
    _topic("validity", "/uld_occ_observer/validity", "std_msgs/msg/String", "reliable", "transient_local"),
    _topic("detection_frame", "/luggage/perception/detection_frame", "luggage_msgs/msg/DetectionFrame", "best_effort"),
    _topic("suction_top", "/luggage/suction_top_domain_v2", "luggage_msgs/msg/SuctionTopDomainV2", "best_effort"),
)

BY_ID = {spec.topic_id: spec for spec in CATALOG}

MOTION = (
    "joint_states",
    "joint_kinematics",
    "tcp_pose",
    "cps_telemetry",
    "cps_rate",
    "robot_fault",
    "joint_motion",
    "executor_status",
    "executor_events",
    "tf",
    "vacuum_io",
    "vacuum_di0",
    "vacuum_do0",
    "vacuum_do1",
    "tf_static",
)
SITE = MOTION + (
    "livox_custom",
    "livox_imu",
    "color_compressed",
    "depth_compressed",
    "color_info",
    "depth_info",
    "camera_imu",
    "clock_sync",
)
PERCEPTION = (
    "joint_states",
    "tf",
    "robot_fault",
    "joint_motion",
    "clock_sync",
    "color_raw",
    "depth_raw",
    "color_info",
    "depth_info",
    "yolo",
    "mask",
    "instance_mask",
    "preprocessed_status",
    "livox_cloud",
    "livox_imu",
    "clock_d555",
    "tf_static",
    "pickup_window",
    "detection_frame",
)
# One representation per sensor. Orin publishes the two LZF1 streams itself.
REPLAY_CONTEXT = (
    "joint_states", "joint_motion", "robot_fault", "tf", "tf_static",
    "clock_sync", "clock_d555", "color_info", "depth_info", "livox_imu",
    "current_box", "vacuum_state", "pickup_window",
)
RAW = REPLAY_CONTEXT + ("color_raw", "depth_zstd", "livox_zstd")
NATIVE = REPLAY_CONTEXT + ("color_raw", "depth_raw", "livox_cloud")
MAP_OUTPUTS = ("lidar_points", "lidar_status", "self_mask_status", "receipts", "validity")
PRESETS = {
    "motion": MOTION, "site": SITE, "perception": PERCEPTION,
    "raw": RAW, "native": NATIVE,
    "pick": RAW + ("yolo", "mask", "instance_mask", "preprocessed_status"),
    "occ": RAW + MAP_OUTPUTS,
    "native_occ": NATIVE + MAP_OUTPUTS,
    "s20": tuple(key for key in MOTION if key not in ("executor_status", "executor_events")),
}
PRESETS["acceptance"] = tuple(dict.fromkeys(
    PRESETS["s20"] + PERCEPTION + MAP_OUTPUTS + ("suction_top", "vacuum_state")))
