from __future__ import annotations

import argparse
import os
import platform
import shutil
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from .record_profiles import POST_TRIGGER_SECONDS, PRE_TRIGGER_SECONDS, selection_error
from .record_topics import BY_ID, CATALOG, PRESETS


@dataclass(frozen=True)
class Mode:
    name: str
    effect: str
    command: str
    packs: tuple[str, ...]
    advanced: tuple[str, ...]
    confirm: str = ""


@dataclass
class Recording:
    mode: Mode
    joints: str
    action: str
    directory: Path
    name: str
    storage: str
    dry_run: bool
    duration: str = "15"
    note: str = ""
    skip_invalid_d555: bool = False

    def arguments(self, token):
        args = [self.action]
        if self.action == "event":
            args.extend(["--mode", self.mode.name, "--joints", self.joints])
        elif self.action == "site":
            args.extend([self.mode.name, "--joints", self.joints])
        args.extend(["--topics", token])
        if self.action == "case":
            args.extend(["-t", self.duration])
        args.extend(["-o", str(self.directory), "-n", self.name])
        if self.note:
            args.extend(["--note", self.note])
        args.extend(["--storage", self.storage])
        if self.skip_invalid_d555:
            args.append("--skip-invalid-d555")
        if self.dry_run:
            args.append("--dry-run")
        return args


_PACKS = ("raw", "motion", "pick", "occ", "all", "custom")
_MODES = (
    Mode("attach", "只订阅已有话题，不启动驱动", "continuous", _PACKS,
         ("native", "site", "perception", "native_occ")),
    Mode("pendant", "启动传感器，用示教器控制，不使能机械臂", "site", _PACKS,
         ("site", "perception")),
    Mode("real", "启动传感器和执行器，将使能机械臂", "site", _PACKS,
         ("site", "perception"), "REAL"),
    Mode("case", "定时静态采集，启动感知和执行器，可使能机械臂，不发抓取指令",
         "case", ("raw", "pick", "all", "custom"), ("perception",), "CASE"),
)
_WINDOW = f"急停前 {PRE_TRIGGER_SECONDS:g} 秒，后 {POST_TRIGGER_SECONDS:g} 秒"
_TRIGGER = "robot_fault"
_SENSORS = {
    "color_raw": "RGB", "color_compressed": "RGB JPEG", "color_info": "彩色内参",
    "depth_raw": "Depth", "depth_zstd": "Depth Zstd", "depth_compressed": "Depth PNG",
    "depth_info": "深度内参", "livox_imu": "LiDAR IMU", "livox_zstd": "LiDAR Zstd",
    "livox_cloud": "LiDAR 点云", "livox_custom": "LiDAR CustomMsg",
}
_LABELS = {
    **_SENSORS, "camera_imu": "相机 IMU", "joint_states": "关节", "joint_motion": "关节运动",
    "tf": "TF", "tf_static": "静态 TF", "robot_fault": "控制器故障",
    "clock_sync": "主时钟", "clock_d555": "相机时钟", "current_box": "当前箱",
    "vacuum_state": "真空状态", "pickup_window": "拾取窗口",
    "detection_frame": "检测帧",
    "yolo": "检测框", "mask": "语义掩码", "instance_mask": "实例掩码",
    "preprocessed_status": "预处理状态", "lidar_points": "滤后点云", "lidar_status": "雷达状态",
    "self_mask_status": "自遮挡状态", "receipts": "地图回执", "validity": "地图有效性",
}
_BACK = "b 返回 / q 取消"


def _disk(directory):
    try:
        path = Path(directory).resolve()
        while not path.exists():
            path = path.parent
        return f"可用 {shutil.disk_usage(path).free / 1e9:.1f} GB"
    except OSError:
        return "可用空间未知"


def _has_mcap():
    try:
        import rosbag2_py
        return "mcap" in rosbag2_py.get_registered_writers()
    except (ImportError, AttributeError, RuntimeError):
        return False


def _has_recorder():
    try:
        from ament_index_python.packages import get_package_prefix
        for package, executable in (("event_recorder", "recorder"),
                                    ("elfin_trajectory_executor", "estop_event_trigger")):
            path = Path(get_package_prefix(package)) / "lib" / package / executable
            if not os.access(path, os.X_OK):
                return False
    except (ImportError, LookupError):
        return False
    return True


def _topics(mode, pack):
    if pack == "all":
        return "all", ()
    if mode.name != "attach":
        if pack == "raw":
            pack = "native"
        elif pack in ("pick", "occ"):
            extra = tuple(key for key in PRESETS[pack] if key not in PRESETS["raw"])
            ids = PRESETS["native"] + extra
            return ",".join(ids), ids
    return pack, PRESETS[pack]


def _group(spec):
    if spec.name.startswith("/camera/"):
        return "D555 相机"
    if spec.name.startswith("/livox/"):
        return "Livox 雷达"
    if spec.name.startswith(("/tf", "/clock_sync/")):
        return "TF 和时钟"
    if spec.name.startswith(("/luggage/", "/uld_occ_observer/")):
        return "感知和地图"
    return "机械臂和真空"


def _catalog(write, mode, selected, *, edit):
    unavailable = set()
    if mode.name != "attach":
        unavailable.update(("depth_zstd", "livox_zstd"))
    if mode.command == "case":
        unavailable.update(("livox_custom", "color_compressed", "depth_compressed"))
    groups = {}
    numbers = {}
    for index, spec in enumerate(CATALOG, 1):
        key = spec.topic_id
        if key in unavailable or (not edit and key not in selected):
            continue
        numbers[str(index)] = key
        if edit:
            mark = "x" if key in selected else " "
            short_type = spec.msg_type.rsplit("/", 1)[-1]
            line = f"  [{mark}] {index:2}  {spec.name}  ({short_type})"
        else:
            line = (f"  {index:2}  {spec.name}\n"
                    f"      {spec.msg_type} · {spec.reliability} · {spec.durability}")
        groups.setdefault(_group(spec), []).append(line)
    if not edit:
        write("话题名 · 消息类型 · 探测 QoS（可靠性和持久性）")
    for group, lines in groups.items():
        write("\n".join([group, *lines]))
    return numbers


def _edit(ask, write, mode, ids):
    selected = set(ids)
    while True:
        numbers = _catalog(write, mode, selected, edit=True)
        keys = ask(f"输入编号切换，可空格分隔 / c 清空 / 回车完成 / {_BACK}").replace(",", " ").split()
        if not keys:
            ordered = tuple(key for key in numbers.values() if key in selected)
            error = selection_error(ordered)
            if not error:
                return ",".join(ordered), ordered
            write(error)
        elif keys == ["b"]:
            return None
        elif keys == ["c"]:
            selected.clear()
        elif all(key in numbers for key in keys):
            selected.symmetric_difference_update({numbers[key] for key in keys})
        else:
            write("编号无效，未更改选择")


def _pack(ask, write, mode, event):
    sensor = "Zstd 深度和雷达" if mode.name == "attach" else "原生深度和雷达点云 (Native)"
    descriptions = {
        "raw": f"Raw     原始 RGB、两路内参、{sensor}、IMU、关节和 TF",
        "motion": "Motion  关节、速度、加速度、jerk、故障、CPS、TF 和真空",
        "pick": "Pick    Raw 加检测框和分割掩码",
        "occ": "OCC     Raw 加滤后点云和地图状态",
        "all": "All     所有话题，含隐藏话题，磁盘用量可能很大",
        "custom": "Custom  从空白开始按编号选择",
        "native": "Native      原始 RGB-D 和 PointCloud2",
        "native_occ": "Native OCC  原始 RGB-D、PointCloud2 和地图回执",
        "site": "Site        Motion 加压缩相机和 Livox CustomMsg",
        "perception": "Perception  原始 RGB-D、YOLO 和 Livox 点云",
    }
    available = {index: key for index, key in enumerate(_PACKS, 1)
                 if key in mode.packs and not (event and key == "all")}
    advanced = False
    while True:
        choices = dict(enumerate(mode.advanced, 1)) if advanced else available
        write("\n[3/4] 选择数据包" + (" · 高级" if advanced else ""))
        for number, key in choices.items():
            write(f"  {number}  {descriptions[key]}")
        if mode.command == "site":
            write("分割和地图需另有节点发布")
        hint = "" if advanced else "a 高级 / "
        key = ask(f"回车选 1 / {hint}d 编号看详情 / e 编号编辑 / {_BACK}")
        if key == "b":
            if not advanced:
                return None
            advanced = False
            continue
        if key == "a":
            advanced = True
            continue
        op = key[:1] if key.startswith(("d", "e")) else ""
        target = key[len(op):].strip() or "1"
        pack = next((p for i, p in choices.items() if target in (str(i), p)), None)
        if not pack:
            write("请选择列出的编号")
            continue
        if pack == "custom":
            token, ids = "", ()
        else:
            token, ids = _topics(mode, pack)
        if op and pack == "all":
            write("All 动态录制所有话题，无法逐项编辑。请用 Custom 指定话题")
        elif op == "d" and pack == "custom":
            write("Custom 初始为空，选 6 可浏览全部可用话题")
        elif op == "d":
            _catalog(write, mode, ids, edit=False)
        elif op == "e" or pack == "custom":
            edited = _edit(ask, write, mode, ids)
            if edited:
                return "custom", *edited
        else:
            return pack, token, ids


def _observe(write, probe, pack, ids, event):
    if probe is None:
        from .record_probe import probe

    if pack == "all":
        write("All 仅抽查 Raw 部分话题，无法估算总量")
        ids = PRESETS["raw"]
    keys = ids + ((_TRIGGER,) if event and _TRIGGER not in ids else ())
    write("正在探测所选话题，约 2 秒。接收频率仅供参考，录制后请核对帧数。")
    result = probe(keys)
    if result.error:
        write(f"探测失败  {result.error}")
        return None

    failed = set()
    issues = {}
    statuses = []
    rate = 0.0
    for key in keys:
        reading = result.readings.get(key)
        label = _LABELS.get(key, key)
        if event and key == _TRIGGER:
            label = f"触发源 {BY_ID[key].name}"
        if reading and key in ids:
            rate += reading.bytes_per_second
        if not reading or reading.issue or not reading.count:
            issue = reading.issue if reading and reading.issue else "未收到消息"
            issues.setdefault(issue, []).append(label)
            failed.add(key)
            continue
        value = f"{reading.hz:.1f} Hz" if reading.hz is not None else f"{reading.count} 条"
        statuses.append(f"{label} {value}")
    for start in range(0, len(statuses), 3):
        write("  " + " · ".join(statuses[start:start + 3]))
    for issue, labels in issues.items():
        write(f"  ! {issue}  {'、'.join(labels)}")
    if rate:
        scope = "已观测部分" if failed or pack == "all" else "已观测"
        suffix = "，按连续写入折算，事件仅写窗口" if event else "，不含文件开销"
        write(f"{scope}消息估算写入 {rate / 1e6:.2f} MB/s，{rate * 3600 / 1e9:.2f} GB/h{suffix}")

    required = set(_SENSORS) if pack != "all" else set()
    if pack == "motion":
        required.update(("joint_states", "joint_motion"))
    if event:
        required.add(_TRIGGER)
    received = set(ids) - failed - {"tf_static"}
    if required & failed or (pack != "all" and not received):
        write("缺少关键数据，无法开始。请检查发布端、域和数据包")
        return None
    if failed:
        write("部分话题缺失，录制可能不完整")
        return "y"
    return ""


def _mode(ask, write, jazzy, event_only):
    write("\n[1/4] 选择现场模式")
    choices = {}
    for index, mode in enumerate(_MODES, 1):
        if event_only and mode.command == "case":
            continue
        blocked = mode.name != "attach" and not jazzy
        flag = " [不可用，需 Jazzy]" if blocked else ""
        write(f"  {index}  {mode.name.title():7}  {mode.effect}{flag}")
        if not blocked:
            choices[str(index)] = choices[mode.name] = mode
    while True:
        mode = choices.get(ask("回车选 1 / q 取消") or "1")
        if not mode:
            write("请选择可用的模式")
            continue
        if mode.command != "site":
            return mode, "n"
        write("已有其他机器发布时选 n，避免重复发布")
        if mode.name == "pendant":
            write("选 n 不连接 CPS，急停触发需外部 /elfin/robot_fault")
        else:
            write("选 n 仍启动执行器并使能机械臂")
        while True:
            joints = ask(f"本机是否发布 /joint_states？ y / n / {_BACK}")
            if joints in ("y", "n"):
                return mode, joints
            if joints == "b":
                break


def _action(ask, write, mode, event_only, has_recorder, dry_run):
    write("\n[2/4] 选择录制方式")
    if mode.command == "case":
        write("Case 仅支持定时连续录制，默认 15 秒")
        return "case"
    if not event_only:
        write("  1  Continuous  连续录制，Ctrl+C 停止")
    enabled = has_recorder or dry_run
    warning = "" if has_recorder else " [缺少 event_recorder 或 estop_event_trigger，实录不可用]"
    write(f"  2  Event       {_WINDOW}{warning}")
    if event_only:
        return "event" if enabled else None
    while True:
        key = ask(f"回车选 1 / {_BACK}")
        if key in ("", "1", "continuous"):
            return mode.command
        if key in ("2", "event") and enabled:
            return "event"
        if key == "b":
            return None
        write("请选择可用的录制方式")


def _review(ask, write, probe, plan, selection):
    pack, token, ids = selection
    mode = plan.mode
    event = plan.action == "event"
    active = mode.name == "attach" and not plan.dry_run
    while True:
        label = _WINDOW if event else "连续录制"
        joint_hint = f" · 本机关节发布 {plan.joints}" if mode.command == "site" else ""
        write(f"\n[4/4] {mode.name.title()} · {label} · {pack.upper()} · {plan.storage}{joint_hint}")
        if ids:
            native = mode.name != "attach" and pack in ("raw", "pick", "occ")
            write(f"已选 {len(ids)} 路" + (" · Native" if native else ""))
        if mode.name != "attach":
            write(f"{mode.effect}。驱动待启动，未探测 · ROS 域 {os.getenv('ROS_DOMAIN_ID') or '7'}")
        if plan.dry_run:
            write("预演 dry-run，未探测，不启动驱动或录制" + ("，仅生成配置" if event else ""))
        if event and not active:
            write(f"急停触发源 {BY_ID[_TRIGGER].name} 未验证，需有控制器故障消息")
        if active:
            confirm = _observe(write, probe, pack, ids, event)
        else:
            confirm = mode.confirm.lower()
        if mode.confirm:
            write("请安排人员值守急停，确认使能风险")
        while True:
            write(f"输出 {plan.directory / plan.name} · {_disk(plan.directory)}")
            duration = f" · 时长 {plan.duration} 秒" if plan.action == "case" else ""
            write(f"备注 {plan.note or '无'}{duration}")
            hints = ["n 改名", "m 备注"]
            filter_available = plan.action == "continuous" and pack == "all"
            if filter_available:
                state = "已跳过 D555 的 5 路不兼容编码" if plan.skip_invalid_d555 else "全量，可能触发 D555 编码报错"
                write(state)
                hints.append("f 切换 D555 过滤")
            if ids:
                hints.append("d 详情")
            if active:
                hints.append("r 重试")
            if plan.action == "case":
                hints.append("t 改时长")
            if confirm == "":
                hints.insert(0, "回车预演" if plan.dry_run else "回车开始")
            elif confirm == "y":
                hints.insert(0, "y 确认缺失仍要录制")
            elif confirm:
                hints.insert(0, f"输入 {mode.confirm} 确认")
            key = ask(" / ".join([*hints, _BACK]))
            if key == "b":
                return None
            if key == "r" and active:
                break
            if key == "f" and filter_available:
                plan.skip_invalid_d555 = not plan.skip_invalid_d555
            elif key == "d" and ids:
                _catalog(write, mode, ids, edit=False)
            elif key == "n":
                new = ask("新名称，回车保留", text=True)
                if new and not new.startswith(".") and "/" not in new:
                    plan.name = new
                elif new:
                    write("名称不能包含 / 或以点开头")
            elif key == "m":
                plan.note = ask("输入备注，回车清空", text=True)
            elif key == "t" and plan.action == "case":
                value = ask("时长（正整数秒）")
                if value.isascii() and value.isdecimal() and value.strip("0"):
                    plan.duration = value.lstrip("0")
                else:
                    write("时长无效")
            elif key == confirm:
                if (plan.directory / plan.name).exists():
                    write("输出目录已存在，请按 n 改名")
                    continue
                return plan.arguments(token)
            else:
                write("请选择上面列出的操作")


def choose(*, event_only=False, dry_run=False, out=None, name=None, note="", storage=None,
           read_line=input, write=print, probe=None, jazzy=None, mcap=None,
           has_recorder=None) -> list[str] | None:
    """Return explicit record.sh arguments or None on cancel, Ctrl+C or EOF."""
    root = Path(out) if out else Path.home() / "robotarm_bags"
    if jazzy is None:
        jazzy = os.getenv("ROS_DISTRO") == "jazzy" and Path("/opt/ros/jazzy/setup.bash").is_file()
    if mcap is None:
        mcap = _has_mcap()
    if has_recorder is None:
        has_recorder = _has_recorder()
    ubuntu = platform.freedesktop_os_release()["PRETTY_NAME"]
    distro = os.getenv("ROS_DISTRO", "未知")
    domain = os.getenv("ROS_DOMAIN_ID", "0")
    write(f"{platform.node()} · {ubuntu} · ROS {distro} · 域 {domain}")
    write(f"{root} · {_disk(root)} · MCAP {'可用' if mcap else '不可用'}")

    def ask(prompt, *, text=False):
        write(prompt)
        answer = read_line().strip()
        if not text and answer.lower() == "q":
            raise EOFError
        return answer if text else answer.lower()

    mode = action = None
    try:
        while True:
            if mode is None:
                mode, joints = _mode(ask, write, jazzy, event_only)
            if action is None:
                action = _action(ask, write, mode, event_only, has_recorder, dry_run)
                if not action:
                    if event_only:
                        return None
                    mode = None
                    continue
            event = action == "event"
            selection = _pack(ask, write, mode, event)
            if not selection:
                action = None
                if mode.command == "case" or event_only:
                    mode = None
                continue
            subdir = {"event": "events", "case": "pickup_cases"}.get(action, "")
            directory = root if out else root / subdir
            writer = storage or ("mcap" if mcap and not event else "sqlite3")
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            default = f"{mode.name}_{selection[0]}_{stamp}"
            plan = Recording(mode, joints, action, directory, name or default, writer, dry_run, note=note)
            args = _review(ask, write, probe, plan, selection)
            if args:
                return args
    except (EOFError, KeyboardInterrupt):
        write("已取消")
        return None


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--script", required=True)
    parser.add_argument("--event-only", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("-o", "--out")
    parser.add_argument("-n", "--name")
    parser.add_argument("--note", default="")
    parser.add_argument("--storage", choices=("mcap", "sqlite3"))
    options = vars(parser.parse_args(argv))
    script = options.pop("script")
    args = choose(**options)
    if args:
        os.execv(script, [script, *args])


if __name__ == "__main__":
    main()
