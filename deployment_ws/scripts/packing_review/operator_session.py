"""One manually triggered H2 preview. No hardware dispatch or progress accounting."""
import argparse
import json
from pathlib import Path
import select
import sys
from time import monotonic


def require_input(stream, expected, spin, timeout):
    print(f'请输入 {expected}，其他输入取消' if expected.startswith('LOAD-') else '输入复核码，其他输入取消', flush=True)
    end = monotonic() + timeout
    while monotonic() < end:
        spin()
        if select.select([stream], [], [], 0)[0]:
            if stream.readline().strip() != expected:
                raise ValueError('未确认，已取消')
            return
    raise TimeoutError('确认超时，请重新开始')


def review_record(receipt, index):
    return dict(box=index, status='REVIEWED_ONLY', authorized=False, execute_requests=0,
                **{key: receipt[key] for key in ('instance_id', 'profile_sha256', 'floor_sha256',
                   'preview_status', 'previous_request_id') if key in receipt},
                mode=receipt.get('status'), prescan_sha256=receipt.get('prescan_sha256'),
                **{k: receipt[k] for k in ('operator_id', 'session_id', 'arrival_id',
                   'request_id', 'plan_digest', 'certificate_id', 'epoch', 'revision')})


def bind_prescan(folder, session, *, baseline=None):
    from luggage_mapping.prescan import load_bundle
    ports, scan = session.ports, session.scan
    meta = baseline or load_bundle(folder, ports.launch['scene_config'], ports.launch['model_sha256'])
    source = meta['identity']
    deadline = monotonic() + session.args.service_timeout_s
    owner, calibration, live = ports.identity(deadline)
    same = owner == meta['owner_id'] and live.epoch == source['epoch']
    restored = (live.epoch == 2 and live.reset_id == meta['checkpoint_sha256']
                and live.observed_revision > source['observed_revision']
                and live.last_integrated_stamp_ns > source['last_integrated_stamp_ns'])
    if (not (same or restored) or owner != scan.owner_id or str(live.epoch) != scan.epoch
            or calibration != meta['calibration_sha256'] or live.state != 'VALID'
            or live.geometry_hash != source['geometry_hash'] or live.config_digest != source['config_digest']):
        raise ValueError('当前地图与预扫描来源不符，或恢复后还没有新融合')
    interval = 0
    if not same:
        pins = ports.parameters('/uld_occ_observer/uld_occ_observer', ['initial_checkpoint_sha256', 'prescan_interval_ms'], deadline)
        if pins[0] != meta['checkpoint_sha256']:
            raise ValueError('未从指定原生检查点启动')
        interval = pins[1] / 1000
    scan.baseline_observed_revision = max(scan.baseline_observed_revision, source['observed_revision'])
    session.emit(prescan=meta['checkpoint_sha256'], source_revision=source['map_revision'],
                 source_epoch=source['epoch'], restored=not same, interval_s=interval)
    return interval


def observation_anchor(ports):
    owners = ports.node.get_publishers_info_by_topic('/joint_states')
    if [p.node_name for p in owners] != ['cps_telemetry']:
        raise ValueError('需要唯一实测 CPS 关节源')
    anchor, _ = ports.measured_joints()
    return anchor


def configure_preview(ports, index, options):
    from previous_box import PreviousBox
    ports.pickup.check_owner()
    if options.previous_review:
        if index != 2 or options.static_prescan or not ports.pickup.profile:
            raise ValueError('SECOND_BOX_REQUIRES_ONLINE_PROFILE')
        ports.previous = PreviousBox.load(options.previous_review, ports)
    elif ports.pickup.profile and index == 2:
        raise ValueError('PREVIOUS_REVIEW_REQUIRED')


def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from manual_handoff import arguments, Session
    from luggage_planning.deploy.manual_preview import PreviewPorts
    from arrival import Arrival, PickupIdentity, guarded_ports
    from report import make_report

    if len(sys.argv) < 2 or sys.argv[1] not in ('1', '2'):
        raise SystemExit('preview 需要箱号 1 或 2')
    index = int(sys.argv.pop(1))
    if any(arg.startswith('--placement-mode') for arg in sys.argv):
        raise SystemExit('本入口固定使用 stack')
    sys.argv.extend(['--placement-mode', 'stack'])
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument('--previous-review', type=Path)
    maps = parser.add_mutually_exclusive_group()
    maps.add_argument('--prescan', type=Path)
    maps.add_argument('--static-prescan', type=Path)
    options, remaining = parser.parse_known_args()
    sys.argv[1:] = remaining
    if '--help' in remaining:
        print('--previous-review 第一箱输出目录  粗标第二箱要求第一箱在线复核记录及放后实测更新')
        print('--static-prescan 目录  仅静态推演，要求原版本不变，不生成 H2 交接')
        print('--prescan 目录  核对在线地图是否来自指定预扫描')
    args = arguments()
    if not sys.stdin.isatty():
        raise SystemExit('上料和复核必须在交互终端确认')
    args.out.mkdir(parents=True, exist_ok=False)
    # Keep DDS alive through Ctrl+C so Arrival can clear its epoch.
    rclpy.init(args=[], signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = rclpy.create_node('packing_preview', use_global_arguments=False)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        executor.spin_once(timeout_sec=.03)

    ports = None
    try:
        ports = guarded_ports(PreviewPorts)(node, executor, args)
        ports.pickup = PickupIdentity(node, ports.launch)
        # Collect the initial window before asking the operator to present a box.
        end = monotonic() + 2 + args.stationary_window_ms / 1000
        while monotonic() < end:
            spin()
        configure_preview(ports, index, options)
        ports.stage = 'joint_source'
        anchor = observation_anchor(ports)
        ports.stage = 'map_identity'
        session = Session(ports, args)
        folder = options.prescan or options.static_prescan
        interval = 0
        if folder:
            from luggage_mapping.prescan import load_bundle
            baseline = load_bundle(folder, ports.launch['scene_config'], ports.launch['model_sha256'])
            interval = bind_prescan(folder, session, baseline=baseline)
        scan = session.scan
        (args.out/'anchor.json').write_text(json.dumps(dict(
            box=index, session=scan.session_id, stamp_ns=anchor[0], joints_rad=anchor[1],
            scene=scan.scene_revision, calibration=scan.calibration_sha256)))
        ports.stage = 'arrival'
        if ports.pickup.profile:
            print('粗标候选，仅限只读。配置摘要', ports.pickup.profile)
        print(f'第 {index} 箱。确认抓取区只有本次上料的一箱，已退出手动控制、工具空载且静止。')
        code = session.challenge[:8]
        if options.static_prescan:
            print('仅限静态推演。请核对预扫描 R', baseline['identity']['map_revision'],
                  '并确认舱内布局、现场障碍和标定未改变。未核验请取消。')
            require_input(sys.stdin, f'LOAD-STATIC-{index}-{code}', spin, 300)
        else:
            require_input(sys.stdin, f'LOAD-{index}-{code}', spin, 300)
        current, _ = ports.measured_joints()
        if any(abs(a-b) > args.stationary_tolerance_rad for a,b in zip(anchor[1], current[1])):
            raise ValueError('当前关节已离开本次观察位')
        with Arrival(node) as arrival:
            ports.arrival = arrival
            session.emit(instance_id=arrival.instance_id, generation=arrival.generation,
                         opened_ns=arrival.opened_ns)
            # Discard pre-confirmation detections. Require subsequent integration and sensing.
            scan.rescan(ports.now(), scan.baseline_observed_revision)
            if interval:
                print(f'正在等待上料后的新融合，采样间隔 {interval:g} 秒', flush=True)
            ports.stage = 'map_integration'
            end = monotonic() + args.service_timeout_s + interval
            while not any(m.status == 'INTEGRATED' and m.input_stamp_ns > scan.opened_ns
                          and str(m.identity.epoch) == scan.epoch and m.accepted_points
                          and (options.static_prescan or m.free_keys + m.hit_keys > 0)
                          for m in ports.receipts):
                if monotonic() >= end:
                    raise TimeoutError('上料后没有符合要求的 OCC 回执，请核对视角、TF 和舱内 hit_keys/free_keys')
                spin()
            ports.stage = 'map_admission'
            control = dict(command='preview', challenge_id=session.challenge,
                           session_id=scan.session_id, operator_id=args.operator_id,
                           manual_control_exited=True, empty_confirmed=True, operator_confirmed=True)
            output = args.out/'review.html'
            scene = Path(ports.launch['scene_config'])
            if options.static_prescan:
                from static_preview import study
                destination, receipt, snap = study(session, baseline, dict(control, static_confirmed=True), anchor[1])
                make_report(destination, output, scene, index, study=(receipt, snap))
            else:
                session.command(control)
                if scan.phase != 'PREVIEW_READY':
                    raise ValueError('未产生计划，请查看 events.jsonl 中的覆盖检查')
                receipt = make_report(scan.preview, output, scene, index)
        ports.stage = 'review'
        print('请在浏览器打开', output.resolve().as_uri(), flush=True)
        print('逐段查看轨迹后输入页面末尾的复核码。仅记录已阅，不授权运动。')
        require_input(sys.stdin, 'REVIEW-'+str(index)+'-'+receipt['plan_digest'][:12], spin, 600)
        (args.out/'reviewed.json').write_text(json.dumps(review_record(receipt, index), indent=2))
        print('复核已记录。未发送执行请求，未累计完成箱数。')
    except (Exception, KeyboardInterrupt) as exc:
        (args.out/'stopped.json').write_text(json.dumps(dict(
            stage=getattr(ports, 'stage', 'startup'), reason=str(exc), authorized=False, execute_requests=0)))
        raise SystemExit(f'预览停止，{exc}') from exc
    finally:
        executor.shutdown(timeout_sec=1)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
