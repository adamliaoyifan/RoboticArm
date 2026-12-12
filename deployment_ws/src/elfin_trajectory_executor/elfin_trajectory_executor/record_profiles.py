"""实机代码 (site / real-cell). Not part of the Gazebo simulation stack.

One recording session: a mode, whether this machine publishes /joint_states,
and the topic ids to keep. event_recorder writes 10s before and 2s after the
controller emergency-stop bit rises.
"""

from __future__ import annotations

import json
import math
import re
import sys
from dataclasses import dataclass
from typing import Iterable, Mapping, Optional, Sequence, TextIO

from .cps_parse import finite_diff_deg_s
from .record_topics import BY_ID, CATALOG, MOTION, PERCEPTION, PRESETS, SITE, TopicSpec

PRE_TRIGGER_SECONDS = 10.0
POST_TRIGGER_SECONDS = 2.0
HISTORY_SECONDS = 12.0
PROFILE_NAME = "selected"
STORAGE_ID = "sqlite3"

_PROFILE_NAME = re.compile(r"[A-Za-z][A-Za-z0-9_]*")
_FAULT_FIELDS = (
    "emergency_stop",
    "error_state",
    "error_code",
    "error_axis",
    "fsm",
    "fsm_desc",
    "error_text",
)


@dataclass(frozen=True)
class RobotFault:
    emergency_stop: int
    error_state: int
    error_code: int
    error_axis: int
    fsm: int
    fsm_desc: str
    error_text: str

    def to_dict(self) -> dict:
        body = {
            "schema": "elfin_robot_fault/v1",
            "emergency_stop": self.emergency_stop,
            "error_state": self.error_state,
            "error_code": self.error_code,
            "error_axis": self.error_axis,
            "fsm": self.fsm,
            "fsm_desc": self.fsm_desc,
            "error_text": self.error_text,
        }
        return body


@dataclass(frozen=True)
class RecordSession:
    mode: str
    publish_joint_states: bool
    topic_ids: tuple


MODES = ("pendant", "real", "attach")

_HEAVY_RAW = {"sensor_msgs/msg/Image", "sensor_msgs/msg/PointCloud2"}
_HEAVY_COMPRESSED = {
    "sensor_msgs/msg/CompressedImage",
    "livox_ros_driver2/msg/CustomMsg",
}


def next_acc_and_jerk(prev_vel, curr_vel, prev_acc, prev_acc_valid, dt_s):
    """Acceleration and jerk in deg, from successive joint-velocity samples.

    CPS does not report joint acceleration or jerk. Both are finite
    differences. Jerk stays absent until the previous acceleration was real,
    so the first acceleration sample does not invent a jerk spike.
    """
    acc = finite_diff_deg_s(prev_vel, curr_vel, dt_s)
    zeros = [0.0] * 6
    if acc is None:
        return zeros, zeros, "none", "none"
    if not prev_acc_valid:
        return acc, zeros, "finite_diff", "none"
    jerk = finite_diff_deg_s(prev_acc, acc, dt_s)
    if jerk is None:
        return acc, zeros, "finite_diff", "none"
    return acc, jerk, "finite_diff", "finite_diff"


def _over_limit(values, limits, source: str) -> list:
    if source == "none" or not limits or len(limits) < 6 or len(values) < 6:
        return [False] * 6
    flags = []
    for index in range(6):
        try:
            limit = float(limits[index])
            value = float(values[index])
        except (TypeError, ValueError):
            flags.append(False)
            continue
        flags.append(limit > 0.0 and abs(value) > limit)
    return flags


def joint_motion_sample(
    q_deg,
    qd_deg_s,
    qdd_deg_s2,
    jerk_deg_s3,
    q_cmd_deg,
    vel_source,
    acc_source,
    jerk_source,
    dt_s,
    limit_vel,
    limit_acc,
    limit_jerk,
    fault: Optional[Mapping] = None,
) -> dict:
    """One sample with the derivatives and limits needed to explain an estop."""

    def _six(values) -> list:
        if not values or len(values) < 6:
            return []
        return [float(values[index]) for index in range(6)]

    def _rad(values) -> list:
        return [math.radians(value) for value in values]

    q = _six(q_deg)
    qd = _six(qd_deg_s)
    qdd = _six(qdd_deg_s2)
    jerk = _six(jerk_deg_s3)
    limits = {
        "vel_deg_s": _six(limit_vel),
        "acc_deg_s2": _six(limit_acc),
        "jerk_deg_s3": _six(limit_jerk),
    }
    sample = {
        "schema": "elfin_joint_motion/v1",
        "dt_s": float(dt_s),
        "q_deg": q,
        "qd_deg_s": qd,
        "qdd_deg_s2": qdd,
        "jerk_deg_s3": jerk,
        "q_rad": _rad(q),
        "qd_rad_s": _rad(qd),
        "qdd_rad_s2": _rad(qdd),
        "jerk_rad_s3": _rad(jerk),
        "q_cmd_deg": _six(q_cmd_deg),
        "sources": {
            "vel": vel_source,
            "acc": acc_source,
            "jerk": jerk_source,
        },
        "limits_deg": limits,
        "over_limit": {
            "vel": _over_limit(qd, limit_vel, vel_source),
            "acc": _over_limit(qdd, limit_acc, acc_source),
            "jerk": _over_limit(jerk, limit_jerk, jerk_source),
        },
    }
    if fault:
        sample["emergency_stop"] = int(fault.get("emergency_stop", 0))
        sample["error_code"] = int(fault.get("error_code", 0))
        sample["error_axis"] = int(fault.get("error_axis", 0))
        sample["error_text"] = str(fault.get("error_text", ""))
        sample["fsm"] = int(fault.get("fsm", -1))
    return sample


def specs_for(topic_ids: Iterable[str]) -> tuple:
    topic_ids = tuple(topic_ids)
    unknown = [topic_id for topic_id in topic_ids if topic_id not in BY_ID]
    if unknown:
        raise ValueError("unknown topic id: %s" % ", ".join(unknown))
    chosen = set(topic_ids)
    return tuple(spec for spec in CATALOG if spec.topic_id in chosen)


def selection_error(topic_ids: Iterable[str]) -> str:
    specs = specs_for(topic_ids)
    if not specs:
        return "至少留一个 topic"
    ordinary = [spec for spec in specs if not spec.context]
    if not ordinary:
        return "至少留一个普通 topic。/tf_static 只作为坐标上下文。"
    livox = [spec for spec in specs if spec.name == "/livox/lidar"]
    if len(livox) > 1:
        return "/livox/lidar 只能留一种。CustomMsg 和 PointCloud2 不能同时录。"
    names = [spec.name for spec in specs]
    if len(names) != len(set(names)):
        return "同一个 topic 名出现了两次"
    return ""


def history_bytes(topic_ids: Iterable[str]) -> int:
    types = {spec.msg_type for spec in specs_for(topic_ids)}
    if types & _HEAVY_RAW:
        return 1073741824
    if types & _HEAVY_COMPRESSED:
        return 536870912
    return 67108864


def preset_name(topic_ids: Sequence[str]) -> str:
    chosen = tuple(spec.topic_id for spec in specs_for(topic_ids))
    for name, preset in PRESETS.items():
        if tuple(spec.topic_id for spec in specs_for(preset)) == chosen:
            return name
    return "custom"


def local_joint_source(mode: str, publish_joint_states: bool) -> str:
    if mode not in MODES:
        raise ValueError(mode)
    if mode == "attach":
        return "none"
    if mode == "pendant":
        return "cps_telemetry" if publish_joint_states else "none"
    if publish_joint_states:
        return "executor"
    return "executor_without_joint_states"


def _sensor_arguments(session: RecordSession) -> tuple:
    sensors = ()
    if "livox_cloud" in session.topic_ids:
        sensors += ("xfer_format:=0",)
    if {"color_raw", "depth_raw"} & set(session.topic_ids):
        sensors += ("publish_raw:=true",)
        if not {"color_compressed", "depth_compressed"} & set(session.topic_ids):
            sensors += ("compress_rgbd:=false",)
    return sensors


def launch_arguments(session: RecordSession) -> tuple:
    if session.mode == "attach":
        return ()
    flag = "true" if session.publish_joint_states else "false"
    return (
        "record_mode:=%s" % session.mode,
        "record:=false",
        "use_rviz:=false",
        "publish_joint_states:=%s" % flag,
        *_sensor_arguments(session),
    )


def session_from_ids(mode: str, publish_joint_states: bool, topic_ids: Iterable[str]) -> RecordSession:
    if mode not in MODES:
        raise ValueError("mode must be pendant, real, or attach")
    if mode == "attach" and publish_joint_states:
        raise ValueError("attach 不在本机启动关节发布")
    topic_ids = tuple(topic_ids)
    error = selection_error(topic_ids)
    if error:
        raise ValueError(error)
    ordered = tuple(spec.topic_id for spec in specs_for(topic_ids))
    if mode != "attach" and {"depth_zstd", "livox_zstd"} & set(ordered):
        raise ValueError("Orin Zstd 话题需要 attach 模式。使用本机驱动请选择 site 或 native")
    return RecordSession(mode, bool(publish_joint_states), ordered)


def session_to_dict(session: RecordSession) -> dict:
    return {
        "mode": session.mode,
        "publish_joint_states": session.publish_joint_states,
        "topic_ids": list(session.topic_ids),
        "preset": preset_name(session.topic_ids),
        "joint_source": local_joint_source(session.mode, session.publish_joint_states),
    }


def session_from_dict(payload: Mapping) -> RecordSession:
    return session_from_ids(
        str(payload["mode"]),
        bool(payload["publish_joint_states"]),
        payload["topic_ids"],
    )


def parse_robot_fault(payload: str) -> Optional[RobotFault]:
    try:
        data = json.loads(payload)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict) or data.get("schema") != "elfin_robot_fault/v1":
        return None
    if any(field not in data for field in _FAULT_FIELDS):
        return None
    try:
        return RobotFault(
            emergency_stop=int(data["emergency_stop"]),
            error_state=int(data["error_state"]),
            error_code=int(data["error_code"]),
            error_axis=int(data["error_axis"]),
            fsm=int(data["fsm"]),
            fsm_desc=str(data["fsm_desc"]),
            error_text=str(data["error_text"]),
        )
    except (TypeError, ValueError):
        return None


def rising_controller_estop(previous: Optional[RobotFault], current: RobotFault) -> bool:
    previous_bit = 0 if previous is None else int(previous.emergency_stop)
    return previous_bit == 0 and int(current.emergency_stop) != 0


def trigger_payload(profile: str, request_id: str, fault: RobotFault) -> str:
    if not _PROFILE_NAME.fullmatch(profile):
        raise ValueError("invalid profile")
    if not request_id or "|" in request_id:
        raise ValueError("invalid request_id")
    text = fault.error_text.replace("|", "/")
    reason = "controller_estop code=%s axis=%s fsm=%s text=%s" % (
        fault.error_code,
        fault.error_axis,
        fault.fsm,
        text,
    )
    return "%s|%s|%s" % (profile, request_id, reason)


def fault_dict_from_reads(state, fsm_id, fsm_desc, error_text: str) -> Optional[dict]:
    """Map HRIF_ReadRobotState fields. Index 7 is the controller emergency stop."""
    if state is None or len(state) < 8:
        return None

    def _int(index: int) -> int:
        try:
            return int(float(state[index]))
        except (TypeError, ValueError):
            return 0

    fault = RobotFault(
        emergency_stop=_int(7),
        error_state=_int(2),
        error_code=_int(3),
        error_axis=_int(4),
        fsm=-1 if fsm_id is None else int(fsm_id),
        fsm_desc="" if fsm_desc is None else str(fsm_desc),
        error_text="" if error_text is None else str(error_text),
    )
    return fault.to_dict()


def _yaml_quote(value: str) -> str:
    return '"%s"' % value.replace("\\", "\\\\").replace('"', '\\"')


def _flow(values: Sequence[str]) -> str:
    return "[" + ", ".join(values) + "]"


def render_recorder_yaml(session: RecordSession, output_directory: str,
                         storage: str = STORAGE_ID) -> str:
    if storage not in ("mcap", "sqlite3"):
        raise ValueError("storage must be mcap or sqlite3")
    error = selection_error(session.topic_ids)
    if error:
        raise ValueError(error)
    specs = specs_for(session.topic_ids)
    ordinary = [spec for spec in specs if not spec.context]
    context = [spec for spec in specs if spec.context]
    selected_names = [spec.name for spec in specs]
    lines = [
        "event_recorder:",
        "  ros__parameters:",
        "    pre_trigger_seconds: %.1f" % PRE_TRIGGER_SECONDS,
        "    post_trigger_seconds: %.1f" % POST_TRIGGER_SECONDS,
        "    history_retention_seconds: %.1f" % HISTORY_SECONDS,
        "    max_event_seconds: 300.0",
        "    output_directory: %s" % _yaml_quote(output_directory),
        "    storage_id: %s" % storage,
        "    history_bytes: %d" % history_bytes(session.topic_ids),
        "    input_bytes: 67108864",
        "    writer_bytes: 536870912",
        "    context_bytes: 16777216",
        "    queue_items: 100000",
        "    max_pending_events: 8",
        "    minimum_free_bytes: 1073741824",
        "    dedup_seconds: 60.0",
        "    trigger_cooldown_seconds: 3.0",
        "    topics: %s" % _flow([spec.name for spec in ordinary]),
        "    types: %s" % _flow([spec.msg_type for spec in ordinary]),
        "    reliability: %s" % _flow([spec.reliability for spec in ordinary]),
        "    durability: %s" % _flow([spec.durability for spec in ordinary]),
        "    context_topics: %s" % _flow([spec.name for spec in context]),
        "    context_types: %s" % _flow([spec.msg_type for spec in context]),
        "    trigger_list: [%s]" % PROFILE_NAME,
        "    default_trigger: %s" % PROFILE_NAME,
        "    triggers:",
        "      %s:" % PROFILE_NAME,
        "        topics: %s" % _flow(selected_names),
    ]
    return "\n".join(lines) + "\n"


def _format_topics(selected: set) -> str:
    rows = ["当前会录这些 topic。输入序号切换，直接回车开始。"]
    for index, spec in enumerate(CATALOG, start=1):
        mark = "x" if spec.topic_id in selected else " "
        kind = "上下文" if spec.context else spec.msg_type
        rows.append("  [%s] %2d  %s  (%s)" % (mark, index, spec.name, kind))
    return "\n".join(rows)


def _toggle(selected: set, line: str) -> str:
    parts = [part for part in line.replace(",", " ").split() if part]
    if not parts:
        return "输入序号，或直接回车"
    for part in parts:
        if not part.isdigit():
            return "序号要是数字: %s" % part
        index = int(part)
        if index < 1 or index > len(CATALOG):
            return "序号超出范围: %s" % part
        topic_id = CATALOG[index - 1].topic_id
        if topic_id in selected:
            selected.remove(topic_id)
        else:
            selected.add(topic_id)
    return ""


def run_menu(read_line, write) -> RecordSession:
    write(
        "\n".join(
            (
                "录制",
                "模式",
                "  1  pendant   示教器。本机不使能手臂",
                "  2  real      本机 executor 使能并执行",
                "  3  attach    不启动驱动，只录已经在跑的 topic",
            )
        )
    )
    mode = ""
    while mode == "":
        answer = read_line().strip().lower()
        if answer in ("1", "pendant"):
            mode = "pendant"
        elif answer in ("2", "real"):
            mode = "real"
        elif answer in ("3", "attach"):
            mode = "attach"
        else:
            write("请输入 1、2 或 3")

    write(
        "\n".join(
            (
                "本机是否发布 /joint_states ?",
                "Orin 和这台录制机器同时发这个 topic 会互相干扰。已经有一边在发时，这里选 n。",
                "  y  本机发布",
                "  n  不发布",
                "     pendant 不启动 cps_telemetry，不占用 CPS",
                "     real 的 executor 仍接管手臂，但不创建 /joint_states 发布者",
                "     本机占着 CPS 时仍发布 /elfin/joint_motion：位置、速度、加速度、jerk、指令和限值",
                "     attach 不能选 y",
            )
        )
    )
    publish = None
    while publish is None:
        answer = read_line().strip().lower()
        if answer in ("y", "yes", "true", "1"):
            if mode == "attach":
                write("attach 不在本机启动关节发布。请输入 n。")
                continue
            publish = True
        elif answer in ("n", "no", "false", "0"):
            publish = False
        else:
            write("请输入 y 或 n")

    write(
        "\n".join(
            (
                "先选一组 topic，之后可以逐个开关。",
                "  1  motion      关节、CPS、TF、真空",
                "  2  site        motion，加上压缩相机和 Livox CustomMsg",
                "  3  perception  原始相机、YOLO、Livox 点云",
                "  4  native      原始 RGB-D 和 PointCloud2",
                *(("  5  raw         RGB 和两份内参，深度与雷达用 Orin Zstd",
                   "  6  pick        raw 加掩码和检测框",
                   "  7  occ         raw 加滤后点云和地图状态") if mode == "attach" else ()),
            )
        )
    )
    presets = ("motion", "site", "perception", "native")
    if mode == "attach":
        presets += ("raw", "pick", "occ")
    selected = set()
    while not selected:
        answer = read_line().strip().lower()
        for number, name in enumerate(presets, 1):
            if answer in (str(number), name):
                selected = set(PRESETS[name])
                break
        if not selected:
            write("请选择上面列出的序号或名称")

    while True:
        write(_format_topics(selected))
        line = read_line()
        if line.strip() == "":
            error = selection_error(selected)
            if error:
                write(error)
                continue
            break
        error = _toggle(selected, line)
        if error:
            write(error)

    session = session_from_ids(mode, publish, selected)
    source = local_joint_source(session.mode, session.publish_joint_states)
    write(
        "模式 %s，本机关节发布 %s，topic 组 %s，急停窗口前 %.0f 秒后 %.0f 秒"
        % (session.mode, source, preset_name(session.topic_ids), PRE_TRIGGER_SECONDS, POST_TRIGGER_SECONDS)
    )
    return session


def _parse_flag_session(argv: Sequence[str]) -> RecordSession:
    mode = ""
    joints = ""
    topics = ""
    index = 0
    while index < len(argv):
        arg = argv[index]
        if arg == "--mode" and index + 1 < len(argv):
            mode = argv[index + 1]
            index += 2
        elif arg == "--joints" and index + 1 < len(argv):
            joints = argv[index + 1].strip().lower()
            index += 2
        elif arg == "--topics" and index + 1 < len(argv):
            topics = argv[index + 1]
            index += 2
        else:
            raise SystemExit("未知参数: %s" % arg)
    if not mode or not joints or not topics:
        raise SystemExit("非交互运行需要 --mode --joints --topics")
    if joints in ("y", "yes", "true", "1"):
        publish = True
    elif joints in ("n", "no", "false", "0"):
        publish = False
    else:
        raise SystemExit("--joints 只能是 y 或 n")
    topic_ids = _topic_ids_from_arg(topics)
    try:
        return session_from_ids(mode, publish, topic_ids)
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc


def _topic_ids_from_arg(topics: str) -> tuple:
    name = topics.strip().lower()
    if name in PRESETS:
        return PRESETS[name]
    ids = []
    for part in topics.split(","):
        token = part.strip()
        if not token:
            continue
        if token in BY_ID:
            ids.append(token)
            continue
        matches = [spec.topic_id for spec in CATALOG if spec.name == token]
        if len(matches) == 1:
            ids.append(matches[0])
            continue
        if len(matches) > 1:
            raise SystemExit("%s 有两种消息类型，请用 livox_custom 或 livox_cloud" % token)
        raise SystemExit("未知 topic: %s" % token)
    return tuple(ids)


def _read_session_stdin() -> RecordSession:
    try:
        payload = json.loads(sys.stdin.read())
    except (TypeError, ValueError) as exc:
        raise SystemExit("session JSON 无法解析") from exc
    try:
        return session_from_dict(payload)
    except (KeyError, TypeError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc


def main(argv: Optional[Sequence[str]] = None, stdin: Optional[TextIO] = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) == 3 and argv[0] == "--site-topics":
        session = session_from_ids(argv[1], False, _topic_ids_from_arg(argv[2]))
        print("bag_topics:=" + ",".join(spec.name for spec in specs_for(session.topic_ids)))
        for arg in _sensor_arguments(session):
            print(arg)
        return 0
    if len(argv) in (2, 3) and argv[0] == "--names":
        session = session_from_ids("attach", False, _topic_ids_from_arg(argv[1]))
        if argv[2:] == ["case"] and set(session.topic_ids).intersection({
            "depth_zstd", "livox_zstd", "livox_custom", "color_compressed", "depth_compressed",
        }):
            raise ValueError("case 仅使用原始图像和 PointCloud2")
        for spec in specs_for(session.topic_ids):
            print(spec.name)
        return 0
    write_yaml = ""
    output_directory = ""
    launch = False
    storage = STORAGE_ID
    kept = []
    index = 0
    while index < len(argv):
        arg = argv[index]
        if arg == "--write-yaml" and index + 1 < len(argv):
            write_yaml = argv[index + 1]
            index += 2
        elif arg == "--output-directory" and index + 1 < len(argv):
            output_directory = argv[index + 1]
            index += 2
        elif arg == "--storage" and index + 1 < len(argv):
            storage = argv[index + 1]
            index += 2
        elif arg == "--launch-args":
            launch = True
            index += 1
        else:
            kept.append(arg)
            index += 1

    if write_yaml or launch:
        if stdin is None:
            session = _read_session_stdin()
        else:
            raw = stdin.read()
            try:
                session = session_from_dict(json.loads(raw))
            except (TypeError, ValueError, KeyError) as exc:
                raise SystemExit(str(exc)) from exc
        if write_yaml:
            if not output_directory:
                raise SystemExit("写 yaml 需要 --output-directory")
            text = render_recorder_yaml(session, output_directory, storage)
            with open(write_yaml, "w", encoding="utf-8") as handle:
                handle.write(text)
        if launch:
            for arg in launch_arguments(session):
                print(arg)
        if not launch and write_yaml:
            print(json.dumps(session_to_dict(session)))
        return 0

    if kept:
        session = _parse_flag_session(kept)
    else:
        if not sys.stdin.isatty():
            raise SystemExit("没有终端。请运行 ./scripts/record.sh，或传入 --mode --joints --topics")
        def _line():
            line = sys.stdin.readline()
            if line == "":
                raise SystemExit("菜单被中断")
            return line

        session = run_menu(_line, lambda text: print(text, file=sys.stderr))
    print(json.dumps(session_to_dict(session)))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except SystemExit as exc:
        if exc.code not in (0, None):
            print(exc.code if isinstance(exc.code, str) else "", file=sys.stderr)
        raise
