"""Local Orin or two-host acceptance. Start each owner once, then attach a passive recorder."""
import argparse
from datetime import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import shlex
import sys
import time

from elfin_trajectory_executor.record_topics import BY_ID, PRESETS

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SCENE = ROOT / 'src/luggage_description/config/scene_tf_site_20261210.yaml'
OBSERVER = ROOT / 'src/uld_occ_observer/config/observer.yaml'


def cli():
    parser = argparse.ArgumentParser(description=__doc__)
    roles = parser.add_subparsers(dest='role', required=True)
    for role, help_text in [('orin', 'D555 + YOLO-World + Mid-360 + OCC'),
                            ('plan', 'S20 只读遥测 + TF + 联合规划服务')]:
        command = roles.add_parser(role, help=help_text)
        mode = command.add_mutually_exclusive_group()
        mode.add_argument('--dry-run', action='store_true')
        command.add_argument('--prescan', type=Path, help='启动本机地图前恢复原生预扫描目录')
        command.add_argument('--scene', type=Path, default=SCENE)
        command.add_argument('--observer', type=Path, default=OBSERVER)
        policies = ('dynamic', 'strict') if role == 'orin' else ('dynamic', 'strict', 'g4', 'g10')
        command.add_argument('--pickup-policy', choices=policies, default='dynamic',
                             help='显式选择吸取规则。区域配置只选箱')
        if role == 'orin':
            command.add_argument('--pickup-contact-hash', default='', help='校验规划端的生效吸取摘要')
        else:
            command.add_argument('--pickup-peak', default='', help='显式覆盖 G4/G10 峰谷差，例如 6mm 或 record')
            command.add_argument('--preview-suction-file', type=Path, help='G4/G10 吸取规则 YAML')
            command.add_argument('--g10-camera', action='store_true',
                                 help='仅限 G10 本机只读预览，试用相机粗标和会话地面')
            command.add_argument('--pickup-region', type=Path, help='本机只读单箱抓取区 YAML')
            command.add_argument('--prescan-interval-ms', type=int, default=0,
                                 help='仅 local 只读预览，可选预扫描增量采样间隔。默认连续融合')
            mode.add_argument('--preflight', action='store_true',
                              help='只检查当前 ROS 域的发布者冲突，不启动设备和规划')
            command.add_argument('--local-orin', choices=('start', 'existing'),
                                 help='在 Orin 本机启动或复用感知和地图')
            command.add_argument('--orin-host', help='通过 SSH 同时启动 Orin，例如 user@orin')
            command.add_argument('--orin-root', type=Path, help='Orin 上的仓库绝对路径')
            command.add_argument('--run-dir', type=Path)
            command.add_argument('--robot-ip', default=os.getenv('ROBOT_IP', '192.168.0.10'))
            command.add_argument('--robot-port', type=int, default=os.getenv('ROBOT_PORT', '10003'))
            command.add_argument('--rate-hz', type=float, default=50.)
    record = roles.add_parser('record', help='仅订阅已有话题，默认交互选题')
    record.add_argument('--topics', help='acceptance、s20、native_occ、all 或逗号分隔的话题 ID')
    record.add_argument('--skip-invalid-d555', action='store_true', help='仅 all，跳过 5 路不兼容编码')
    record.add_argument('--list', action='store_true')
    record.add_argument('--dry-run', action='store_true')
    record.add_argument('-n', '--name')
    record.add_argument('-o', '--out', type=Path)
    record.add_argument('--storage', choices=('sqlite3', 'mcap'))
    check = roles.add_parser('check', help='检查唯一关节源、传感器流、OCC 和规划服务')
    check.add_argument('--s20-only', action='store_true', help='仅检查 S20 和规划服务')
    return parser.parse_args()


def record(args):
    if args.list or not args.topics:
        print('预设组  ' + ', '.join([*PRESETS, 'all (含隐藏话题)']))
        for i, spec in enumerate(BY_ID.values(), 1):
            print(f'{i:2}  {spec.topic_id:22} {spec.name}  {spec.msg_type}')
        if args.list:
            return
        if not sys.stdin.isatty():
            raise SystemExit('非交互录制请指定 --topics')
        selection = input('输入预设组或话题编号，用空格分隔 [acceptance]，q 退出 > ').strip()
        if selection == 'q':
            return
        ids = dict(enumerate(BY_ID, 1))
        args.topics = ','.join(ids.get(int(s), s) if s.isdecimal() else s
                               for s in selection.replace(',', ' ').split()) or 'acceptance'
    cmd = [str(HERE / 'record.sh'), 'continuous', '--topics', args.topics]
    if args.storage or args.topics != 'all':
        cmd.extend(['--storage', args.storage or 'sqlite3'])
    if args.skip_invalid_d555:
        cmd.append('--skip-invalid-d555')
    if args.name:
        cmd.extend(['-n', args.name])
    if args.out:
        cmd.extend(['-o', str(args.out)])
    if args.dry_run:
        cmd.append('--dry-run')
    os.execv(cmd[0], cmd)


def planning_args(args, common):
    if not (args.robot_ip.strip() and 0 < args.robot_port < 65536
            and math.isfinite(args.rate_hz) and args.rate_hz >= 1):
        raise SystemExit('无效的 S20 地址、端口或采样率')
    run = args.run_dir or Path.home() / 'robotarm_bags' / datetime.now().strftime('plan_%Y%m%d_%H%M%S_%f')
    if run.exists():
        raise SystemExit(f'规划目录已存在 {run}')
    return dict(common, plan_only='true', start_executor='false', start_d555='false',
                start_perception='false', start_scene='true', start_planning='true',
                use_moveit='true', map_owner='external', operation_search_mode='canonical',
                operation_run_dir=str(run.resolve()))


def orin_command(common):
    """Leave empty defaults to the launch declarations. ROS rejects name:=."""
    return [str(HERE / 'orin_perception.sh'), '--with-map', 'semantic_device:=cuda',
            'publish_suction_top_domain:=true', 'pickup_mode:=continuous',
            *(key + ':=' + value for key, value in common.items() if value != '')]


def perception_command(args, common):
    if args.local_orin:
        if args.orin_host or args.orin_root:
            raise SystemExit('单机模式不支持 SSH 参数')
        if os.getenv('ROS_LOCALHOST_ONLY') == '1' and not args.dry_run:
            raise SystemExit('orin_perception.sh 使用网络发现，请先 unset ROS_LOCALHOST_ONLY')
        if args.local_orin == 'existing':
            return []
        return ['env', 'ORIN_REQUIRE_JUMBO=1', *orin_command(common)]
    if not args.orin_host and not args.orin_root:
        return []
    if not args.orin_host or not args.orin_root or not args.orin_root.is_absolute():
        raise SystemExit('同时指定 --orin-host 与绝对路径 --orin-root')
    if os.getenv('ROS_LOCALHOST_ONLY') == '1' and not args.dry_run:
        raise SystemExit('双机模式不支持 ROS_LOCALHOST_ONLY=1')
    if args.scene != SCENE or args.observer != OBSERVER:
        raise SystemExit('自定义配置请在两台主机上分别启动，核对配置摘要')
    command = ['env', 'ROS_DOMAIN_ID=' + os.environ['ROS_DOMAIN_ID'],
               str(args.orin_root / 'deployment_ws/scripts/acceptance.sh'), 'orin']
    if args.pickup_policy == 'strict':
        # Use the sensor host's local device file and pin it to the planner's effective policy.
        command.extend(['--pickup-policy', 'strict', '--pickup-contact-hash', common['pickup_contact_hash']])
    return ['ssh', '-tt', '-oBatchMode=yes', '-oConnectTimeout=10', '--', args.orin_host,
            'exec ' + shlex.join(command)]


def plan(args, settings, perception):
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription, LaunchService
    from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, Shutdown
    from launch.event_handlers import OnProcessExit
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import Node

    model = Path("/proc/device-tree/model")
    jetson = Path("/etc/nv_tegra_release").exists() or (model.exists() and "Orin" in model.read_text())
    if jetson and not args.local_orin:
        raise SystemExit('Orin 本机只读规划请使用 orin_plan.sh')
    path = Path(get_package_share_directory('luggage_planning')) / 'launch/hardware_packing.launch.py'
    monitor = Node(package='elfin_trajectory_executor', executable='cps_telemetry',
                   name='cps_telemetry', output='screen', parameters=[dict(use_sim_time=False,
                   robot_ip=args.robot_ip, robot_port=args.robot_port, rate_hz=args.rate_hz)])
    failed = []

    def stopped(event, context):
        if not context.is_shutdown:
            failed.append(event.process_name)
            return [Shutdown(reason=f'{event.process_name} exited')]

    # Propagate shutdown even if a supervisor signals only this process.
    service = LaunchService(argv=[], noninteractive=True)
    service.include_launch_description(LaunchDescription([
        RegisterEventHandler(OnProcessExit(on_exit=stopped)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=settings.items()),
        monitor,
        *([ExecuteProcess(cmd=perception, cwd=str(ROOT), output='screen',
                          sigterm_timeout='15')] if perception else []),
    ]))
    status = service.run()
    if failed:
        raise SystemExit(f'验收进程提前退出 {failed}')
    return status


def check_feedback(samples):
    if len(samples) < 2:
        raise SystemExit('未持续收到 CPS 遥测')
    data = json.loads(samples[-1].data)
    if data.get('schema') != 'elfin_cps_telemetry/v6':
        raise SystemExit('需要 S20 遥测 v6，请检查工作区版本')
    motion = data['joint_motion']
    print('S20', data['rate_hz_act'], 'Hz', motion['sources'], '电流 A', data['i_a'])
    print('指令速度来源', data['q_cmd_vel_source'], '指令电流来源', data['i_cmd_source'])
    fields = [data['q_rad'], data['qd_rad_s'], data['qdd_rad_s2'], motion['jerk_rad_s3'], data['i_a']]
    if (not all(len(v) == 6 and all(map(math.isfinite, v)) for v in fields)
            or not all(data['sample_ok'][key] for key in ('acs', 'cur'))
            or any(motion['sources'][key] == 'none' for key in ('vel', 'acc', 'jerk'))):
        raise SystemExit('S20 反馈不完整')


def query(node, name, service_type, request):
    import rclpy
    service = node.create_client(service_type, name)
    if not service.wait_for_service(timeout_sec=1.):
        raise SystemExit(f'未发现服务 {name}')
    future = service.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=2.)
    if not future.done():
        raise SystemExit(f'查询超时 {name}')
    return future.result()


def check_planner(node, mask_status):
    from luggage_description.scene_tf_config_utils import load_scene_tf_config
    from luggage_planning.motion.static_workspace import required_static_object_ids
    from moveit_msgs.msg import PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python

    def params(owner, *names):
        response = query(node, '/' + owner + '/get_parameters', GetParameters,
                         GetParameters.Request(names=list(names)))
        return [parameter_value_to_python(v) for v in response.values]

    if (params('move_group', 'allow_trajectory_execution') != [False]
            or params('vacuum_controller', 'backend') != ['stub']):
        raise SystemExit('需要只规划模式和模拟真空接口')
    scene, geometry, config = params('joint_operation_prepare', 'scene_tf_config',
                                     'observer_geometry_file', 'observer_config_file')
    request = GetPlanningScene.Request()
    request.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
    world = query(node, '/get_planning_scene', GetPlanningScene, request).scene.world
    missing = required_static_object_ids(load_scene_tf_config(scene)) - {o.id for o in world.collision_objects}
    if missing:
        raise SystemExit(f'MoveIt 缺少静态物体 {sorted(missing)}')
    if mask_status is not None:
        xml, srdf = params('joint_operation_prepare', 'robot_description', 'robot_description_semantic')
        model = hashlib.sha256((xml + srdf).encode()).hexdigest()
        if not any('model_sha256=' + model in msg.data.split() for msg in mask_status):
            raise SystemExit('未收到与规划模型匹配的 LiDAR 自遮挡过滤状态')
    return geometry, config


def check_map(node, receipts, geometry, config):
    from luggage_mapping.observer import ObserverConfiguration
    from uld_occ_observer.srv import GetValidity

    expected = ObserverConfiguration.load(geometry, config)
    state = query(node, '/uld_occ_observer/get_validity', GetValidity, GetValidity.Request())
    print('OCC', state.state, state.reason, 'epoch', state.epoch, 'transition R', state.map_revision)
    if len(state.reset_id) == 64:
        import rclpy
        from rcl_interfaces.srv import GetParameters
        params = query(node, '/uld_occ_observer/uld_occ_observer/get_parameters', GetParameters,
                       GetParameters.Request(names=['initial_checkpoint_sha256', 'prescan_interval_ms']))
        if params.values[0].string_value == state.reset_id:
            interval = params.values[1].integer_value / 1000
            print('预扫描 SHA256', state.reset_id, '增量采样间隔秒', interval, flush=True)
            if interval and not any(r.status == 'INTEGRATED' for r in receipts):
                end = time.monotonic() + interval + 2
                while time.monotonic() < end and not any(r.status == 'INTEGRATED' for r in receipts):
                    rclpy.spin_once(node, timeout_sec=.1)
                state = query(node, '/uld_occ_observer/get_validity', GetValidity, GetValidity.Request())
    integrated = [r.identity for r in receipts if r.status == 'INTEGRATED' and r.identity.epoch == state.epoch]
    if integrated:
        print('最新融合 R', integrated[-1].map_revision, 'observed', integrated[-1].observed_revision)
    if (state.geometry_hash != expected.descriptor()['geometry_hash']
            or state.config_digest != expected.config_digest):
        raise SystemExit('Orin 地图与规划端几何或配置不一致')
    if integrated and not any(r.free_keys or r.hit_keys for r in receipts if r.status == 'INTEGRATED'):
        print('本次回执没有舱内空闲或命中栅格，请核对 Livox 视角和 TF。静态推演不能替代实时验收。')
    if (node.count_publishers('/uld_occ_observer/receipts') != 1 or state.state != 'VALID'
            or not any(r.status == 'INTEGRATED' and r.accepted_points and r.hit_keys + r.free_keys
                       and r.identity.epoch == state.epoch and r.identity.geometry_hash == state.geometry_hash
                       and r.identity.config_digest == state.config_digest for r in receipts)):
        raise SystemExit('未确认唯一、有效且正在融合的 OCC 地图')


def check_owners(node, role, owners, local_orin):
    conflicts = []
    if role == 'plan':
        names = set(node.get_node_names())
        joint_nodes = set(owners) | ({'trajectory_executor', 'cps_telemetry'} & names)
        if joint_nodes:
            conflicts.append(f'关节发布者或执行器已存在 {sorted(joint_nodes)}')
        if local_orin:
            scene = {'robot_state_publisher', 'container_tf_publisher', 'scene_assets'} & names
            if scene:
                conflicts.append(f'规划端会启动 scene_hardware.launch.py，请先退出已有场景 {sorted(scene)}')
    if role == 'orin' or local_orin:
        expected = 1 if local_orin == 'existing' else 0
        for topic in ('/uld_occ_observer/receipts', '/livox/lidar', '/camera/d555/color/image_raw'):
            count = node.count_publishers(topic)
            if count != expected:
                conflicts.append(f'{topic} 需要 {expected} 个发布者，发现 {count}')
    if conflicts:
        if local_orin == 'start':
            conflicts.append('默认启动感知和 OCC。仅当已运行完整感知和建图时，才可用 --plan-only 复用。')
        raise SystemExit('\n'.join(conflicts))


def wait_for_prepare(node, timeout=15.0):
    """Match the actual server without submitting a planning request."""
    import rclpy
    from luggage_msgs.srv import PrepareJointOperationV2

    name = '/joint_operation/prepare'
    try:
        client = node.create_client(PrepareJointOperationV2, name)
    except RuntimeError as exc:
        raise SystemExit(f'无法创建 {name} 的 PrepareJointOperationV2 客户端，{exc}') from exc
    try:
        if client.service_is_ready():
            return
        start = time.monotonic()
        print(f'等待联合规划服务 {name}，最多 {timeout:g} 秒', flush=True)
        while not client.service_is_ready():
            remaining = timeout - (time.monotonic() - start)
            if remaining <= 0:
                visible = 'joint_operation_prepare' in node.get_node_names()
                state = '可见' if visible else '未发现'
                raise SystemExit(
                    f'联合规划服务 {name} 等待 {timeout:g} 秒超时，'
                    f'joint_operation_prepare 节点{state}，'
                    '未匹配 PrepareJointOperationV2 服务端。请检查 local 或 plan 的启动日志')
            rclpy.spin_once(node, timeout_sec=min(remaining, 0.1))
        print(f'{name} 已就绪，等待 {time.monotonic() - start:.2f} 秒', flush=True)
    finally:
        node.destroy_client(client)


def graph(role, s20_only=False, local_orin=None):
    import rclpy
    from rclpy.action.graph import get_action_server_names_and_types_by_node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = rclpy.create_node('acceptance_probe', enable_rosout=False)
    try:
        samples, receipts, mask_status = [], [], []
        if role == 'check':
            node.create_subscription(String, '/elfin/cps_telemetry', samples.append, qos_profile_sensor_data)
            if not s20_only:
                from uld_occ_observer.msg import UpdateReceipt
                node.create_subscription(UpdateReceipt, '/uld_occ_observer/receipts', receipts.append, 10)
                node.create_subscription(String, '/luggage/observation/lidar_status',
                                         mask_status.append, qos_profile_sensor_data)
        end = time.monotonic() + 2
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if role == 'check':
            initial = [p.node_name for p in node.get_publishers_info_by_topic('/joint_states')]
            if initial != ['cps_telemetry']:
                raise SystemExit(f'需要唯一只读 CPS 关节源，当前 /joint_states {initial}')
            wait_for_prepare(node)
        # Recheck ownership and execution conflicts after discovery has settled.
        owners = [p.node_name for p in node.get_publishers_info_by_topic('/joint_states')]
        if role != 'orin' and any(
                'control_msgs/action/FollowJointTrajectory' in types
                for pair in node.get_node_names_and_namespaces()
                for _, types in get_action_server_names_and_types_by_node(node, *pair)):
            raise SystemExit('已发现轨迹执行服务，拒绝只读验收')
        if role != 'check':
            check_owners(node, role, owners, local_orin)
        else:
            print('/joint_states', owners)
            if owners != ['cps_telemetry'] or 'trajectory_executor' in node.get_node_names():
                raise SystemExit('需要唯一只读 CPS 关节源')
            check_feedback(samples)
            geometry, config = check_planner(node, None if s20_only else mask_status)
            if not s20_only:
                check_map(node, receipts, geometry, config)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def launch_settings(args):
    """Pin shared policy once. Only the perception host restores the native checkpoint."""
    common = dict(scene_tf_config=str(args.scene.resolve()), observer_config_file=str(args.observer.resolve()))
    for path in common.values():
        if not Path(path).is_file():
            raise SystemExit(f'找不到配置文件 {path}')
        print(path, hashlib.sha256(Path(path).read_bytes()).hexdigest())
    mapping = common.copy()
    region = getattr(args, 'pickup_region', None)
    if region:
        if args.local_orin != 'start':
            raise SystemExit('--pickup-region 仅用于新启动的 local')
        from luggage_perception.pickup_region import PickupRegion
        print('单箱抓取区', PickupRegion.load(region))
        mapping['pickup_region_file'] = str(region.resolve())
    if args.role == 'plan' and (args.pickup_policy != 'dynamic' or args.preview_suction_file
                                or args.pickup_peak or args.g10_camera):
        from luggage_description.pickup_profile import resolve_pickup_profile, pickup_parameters, peak_override
        policy = args.preview_suction_file
        if args.pickup_policy in ('g10', 'g4'):
            if args.local_orin != 'start' or not args.prescan:
                raise SystemExit('G4/G10 吸取规则需要本机预扫描')
            policy = policy or HERE.parent/'config/g10_suction.yaml'
        if args.g10_camera and (args.pickup_policy != 'g10' or not region):
            raise SystemExit('--g10-camera 需要 --pickup-policy g10、本机预扫描和抓取区')
        camera = HERE.parent/'config/g10_camera_preview.yaml' if args.g10_camera else None
        profile = resolve_pickup_profile(
            scene=args.pickup_policy, suction_file=policy or '', camera_file=camera or '',
            overrides=peak_override(args.pickup_peak),
            camera_sha256=json.loads(camera.read_text())['profile_sha256'] if camera else '')
        if args.pickup_policy != 'dynamic':
            parameters = pickup_parameters(profile)
            common.update(parameters)
            mapping.update(parameters)
            print('吸取规则', profile.scene, profile.source, profile.source_sha256,
                  '生效 SHA256', profile.model.identity_hash)
        if policy:
            limit = profile.model.max_peak_to_valley_m
            print(profile.scene.upper(), '峰谷差', '只记录' if limit is None else f'{limit*1000:g} mm', policy)
        if camera:
            print('G10 相机候选粗标，仅只读预览', profile.camera_sha256)
            mapping.update(preview_profile_file=str(camera), preview_profile_sha256=profile.camera_sha256)
            common['preview_profile_sha256'] = profile.camera_sha256
    elif args.role == 'orin' and (args.pickup_policy == 'strict' or args.pickup_contact_hash):
        from luggage_description.pickup_profile import resolve_pickup_profile, pickup_parameters
        profile = resolve_pickup_profile(scene=args.pickup_policy, expected_contact_hash=args.pickup_contact_hash)
        mapping.update(pickup_parameters(profile))
    interval = getattr(args, 'prescan_interval_ms', 0)
    if interval and (not args.prescan or not 0 < interval <= 86400000):
        raise SystemExit('--prescan-interval-ms 需要 --prescan，范围 1 至 86400000')
    if args.prescan:
        if args.role != 'orin' and args.local_orin != 'start':
            raise SystemExit('--prescan 仅用于 local 或 orin 新启动的地图')
        from luggage_mapping.prescan import load_bundle
        try:
            meta = load_bundle(args.prescan, args.scene)
        except (ValueError, KeyError, OSError) as error:
            raise SystemExit(f'预扫描拒绝加载，{error}') from error
        if interval:
            mapping['prescan_interval_ms'] = str(interval)
            print('只读预览，OCC 采样间隔 ms', interval)
        mapping['prescan'] = str(args.prescan.resolve())
        if meta['schema'] == 'orin_prescan_v1':
            mapping['legacy_masks_file'] = str(HERE.parent/'config/g10_legacy_masks.json')
        print('预扫描', meta['checkpoint_sha256'], 'R', meta['identity']['map_revision'])
    return common, mapping


def main():
    args = cli()
    print('ROS_DOMAIN_ID=' + os.environ['ROS_DOMAIN_ID'], flush=True)
    if args.role == 'record':
        return record(args)
    if args.role == 'check':
        from elfin_trajectory_executor.record_probe import probe
        graph('check', args.s20_only)
        keys = ('joint_states', 'joint_motion', 'joint_kinematics', 'tcp_pose', 'robot_fault')
        if not args.s20_only:
            keys += ('color_raw', 'depth_raw', 'color_info', 'depth_info', 'yolo', 'livox_cloud', 'lidar_points')
        report = probe(keys, seconds=4)
        if report.error:
            raise SystemExit(report.error)
        for key, value in report.readings.items():
            print(BY_ID[key].name, value.count, value.issue)
        return int(any(row.issue for row in report.readings.values()))

    common, mapping = launch_settings(args)
    if args.role == 'orin':
        cmd = orin_command(mapping)
        print(shlex.join(cmd), flush=True)
        if not args.dry_run:
            graph('orin')
            os.environ['ORIN_REQUIRE_JUMBO'] = '1'
            os.chdir(ROOT)
            os.execv(cmd[0], cmd)
        return
    settings = planning_args(args, common)
    perception = perception_command(args, mapping)
    if perception:
        print(shlex.join(perception))
    elif args.local_orin:
        print('复用本机感知与地图')
    print(f'cps_telemetry monitor_only {args.robot_ip}:{args.robot_port} {args.rate_hz} Hz')
    print('hardware_packing.launch.py', json.dumps(settings, indent=2), flush=True)
    if not args.dry_run:
        with (Path.home() / '.s20-acceptance.lock').open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise SystemExit('本机已启动 S20 验收') from None
            graph('plan', local_orin=args.local_orin)
            if args.preflight:
                print('ROS 发布者检查通过，未启动设备和规划。')
                return
            return plan(args, settings, perception)


if __name__ == '__main__':
    sys.exit(main())
