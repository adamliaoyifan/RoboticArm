"""Resolve a restored G10 study from the current ROS graph, never from directory order."""
import argparse
from datetime import datetime
import json
import math
import yaml
import os
from pathlib import Path
import sys
from types import SimpleNamespace
from time import monotonic


DEFAULT_CONFIG = Path(__file__).resolve().parents[2]/'config/g10_preview.yaml'
LIMITS = ('stationary_window_ms', 'stationary_tolerance_rad', 'max_age_ms',
          'prepare_budget_s', 'candidate_limit', 'service_timeout_s')


def settings(path):
    from luggage_description.runtime_profile import StrictLoader
    try:
        data = yaml.load(path.read_text(), Loader=StrictLoader)
    except yaml.YAMLError as error:
        raise ValueError("无效的推演配置") from error
    fields = {'operator_id', 'target', *LIMITS}
    if not isinstance(data, dict):
        raise ValueError('需要 YAML 参数表')
    if set(data) != fields:
        raise ValueError(f'配置缺失 {fields-data.keys()} 或包含未知参数 {data.keys()-fields}')
    operator = data['operator_id']
    if type(operator) not in (str, int) or not str(operator).strip() or str(operator).strip().startswith('-'):
        raise ValueError('operator_id 无效')
    data['operator_id'] = str(operator).strip()
    target = data['target']
    if not isinstance(target, list) or len(target) != 6 or any(type(v) is not int for v in target):
        raise ValueError('target 必须是六个整数')
    if any(not 0 <= a < b for a,b in zip(target[:3], target[3:])):
        raise ValueError('target 需要非负下界且上界大于下界')
    for name in LIMITS:
        v = data[name]
        if name in ('stationary_window_ms', 'max_age_ms', 'candidate_limit') and type(v) is not int:
            raise ValueError(f'{name} 需要整数')
        if type(v) not in (int, float) or not math.isfinite(v) or v < 0 or (v == 0 and name != 'stationary_tolerance_rad'):
            raise ValueError(f'{name} 数值无效')
    if data['stationary_window_ms'] > data['max_age_ms']:
        raise ValueError('stationary_window_ms 不能超过 max_age_ms')
    if data['candidate_limit'] > 32:
        raise ValueError('candidate_limit 不能超过 32')
    return data


def discover(config):
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rclpy.executors import SingleThreadedExecutor
    from luggage_mapping.prescan import digest, load_bundle
    from luggage_planning.deploy.manual_preview import PreviewPorts
    if __package__:
        from .operator_session import bind_prescan
    else:
        from operator_session import bind_prescan

    rclpy.init(args=[])
    node = rclpy.create_node('packing_inputs')
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def parameter(owner, key):
        client = node.create_client(GetParameters, owner+'/get_parameters')
        if not client.wait_for_service(timeout_sec=6):
            raise ValueError('参数服务未就绪 ' + owner)
        future = client.call_async(GetParameters.Request(names=[key]))
        executor.spin_until_future_complete(future, timeout_sec=5)
        if not future.done() or not future.result().values[0].string_value:
            raise ValueError('缺少 ' + key + '，请确认 local 使用了 --prescan')
        return Path(future.result().values[0].string_value)

    try:
        checkpoint = parameter('/uld_occ_observer/uld_occ_observer', 'initial_checkpoint')
        geometry = parameter('/joint_operation_prepare', 'observer_geometry_file')
        run = geometry.parents[2]
        launch = json.loads((run/'launch.json').read_text())
        if Path(launch['map_owner']['geometry_file']) != geometry or checkpoint.name != 'map.checkpoint':
            raise ValueError('运行目录或检查点不匹配')
        folder = checkpoint.parent
        meta = load_bundle(folder, launch['scene_config'], launch['model_sha256'])
        scene = digest(folder/'scene.yaml')
        # Discovery reads identity only. The study takes its own site limits.
        args = SimpleNamespace(run_dir=run, max_age_ms=config['max_age_ms'], service_timeout_s=config['service_timeout_s'],
                               scene_sha256=scene, calibration_sha256=meta['calibration_sha256'])
        ports = PreviewPorts(node, executor, args)
        until = monotonic()+2
        while monotonic() < until:
            executor.spin_once(timeout_sec=.05)
        owner, _, validity = ports.identity(monotonic()+args.service_timeout_s)
        scan = SimpleNamespace(owner_id=owner, epoch=str(validity.epoch), baseline_observed_revision=0)
        bind_prescan(folder, SimpleNamespace(ports=ports, args=args, scan=scan, emit=lambda **kw: None),
                     baseline=meta)
        latest = next((r.identity for r in reversed(ports.receipts)
                       if r.status == 'INTEGRATED' and r.identity.epoch == validity.epoch), None)
        pickup = launch['pickup_profile']
        print('吸取规则', pickup['scene'], '生效 SHA256', pickup['contact_model_hash'])
        profile = launch.get('profile_sha256')
        if latest is None:
            raise ValueError('没有当前在线地图回执')
        if not profile and latest.map_revision != meta['identity']['map_revision']:
            raise ValueError('没有当前回执或地图版本已改变，静态推演停止')
        print('运行目录', run)
        print('预扫描', folder, f'E{validity.epoch} R{latest.map_revision}')
        print('场景 SHA256', scene)
        print('标定 SHA256', meta['calibration_sha256'])
        if profile:
            print('粗标候选，仅限只读，要求上料后在线融合。配置 SHA256', profile)
        print('检查范围上界 XYZ', *ports.config.dimensions_xyz)
        return dict(folder=folder, run=run, scene=scene, calibration=meta['calibration_sha256'],
                    shape=ports.config.dimensions_xyz, profile=profile,
                    location=launch['map_owner'].get('location'), input_sources=launch.get('input_sources'))
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def check_region(info, config):
    if any(b > n for b,n in zip(config['target'][3:], info['shape'])):
        raise ValueError(f"target 超出地图上界 {info['shape']}")


def preview_options(info, box, previous):
    if info.get('profile'):
        if box == '2' and not previous:
            raise ValueError('粗标第二箱请提供 --previous-review 第一箱输出目录')
        if box == '2':
            return ['--prescan', str(info['folder']), '--previous-review', str(previous)]
        if not previous:
            return ['--prescan', str(info['folder'])]
    if previous:
        raise ValueError('--previous-review 只用于在线粗标第二箱')
    return ['--static-prescan', str(info['folder'])]


def collect(info, box, config, ask=input, *, previous=None):
    check_region(info, config)
    if ask('请与核准记录核对显示的摘要及推演配置，匹配时输入 MATCH，其他输入取消\n').strip() != 'MATCH':
        raise ValueError('场景、标定与配置未确认')
    out = info['run'].parent / datetime.now().strftime(f'g10-box{box}-review-%Y%m%d-%H%M%S-%f')
    print('复核目录', out)
    argv = [box, *preview_options(info, box, previous), '--run-dir', str(info['run']),
            '--out', str(out), '--operator-id', config['operator_id'], '--scene-sha256', info['scene'],
            '--calibration-sha256', info['calibration'], '--target', *map(str, config['target'])]
    for key in LIMITS:
        argv.extend(['--'+key.replace('_','-'), str(config[key])])
    return argv


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='已恢复的预扫描只读复核')
    parser.add_argument('box', choices=['1', '2'])
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG, help='静态推演 YAML，默认 %(default)s')
    parser.add_argument('--previous-review', type=Path, help='粗标第二箱需要第一箱的在线复核输出目录')
    parser.add_argument('--check', action='store_true', help='只检查配置、在线来源和版本')
    opts = parser.parse_args()
    try:
        print('推演配置', opts.config)
        config = settings(opts.config)
        print(yaml.safe_dump(config, sort_keys=False, default_flow_style=None).strip())
        info = discover(config)
        check_region(info, config)
        preview_options(info, opts.box, opts.previous_review)
        if not opts.check:
            if not sys.stdin.isatty():
                raise ValueError('需要交互终端')
            arguments = collect(info, opts.box, config, previous=opts.previous_review)
            sys.stdout.flush()
            os.execv(sys.executable, [sys.executable, '-B', str(Path(__file__).with_name('operator_session.py')),
                                      *arguments])
    except (yaml.YAMLError, OSError, ValueError, RuntimeError, KeyError, EOFError, KeyboardInterrupt) as exc:
        raise SystemExit(f'复核停止 {exc}') from exc
