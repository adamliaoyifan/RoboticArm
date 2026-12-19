"""First-box study terminal. No operation, trajectory or tool client."""
import argparse
from contextlib import contextmanager
from datetime import datetime
import json
from pathlib import Path
import sys
import select
from threading import Event, Thread
from time import monotonic
from types import SimpleNamespace

import guided
from packing_review.study_launch import installed, matching, pin


def bind_graph(node, client, service='/g10/study/prepare'):
    from rclpy.qos import qos_check_compatible, QoSCompatibility, QoSProfile
    from study_frames import DEPTH, RGB, YOLO
    from rclpy.qos import qos_profile_sensor_data

    servers = [owner for owner in node.get_node_names_and_namespaces()
               if service in dict(node.get_service_names_and_types_by_node(*owner))]
    if servers != [('plane_study', '/')] or not client.service_is_ready():
        raise ValueError('UNIQUE_COMPATIBLE_STUDY_SERVICE_REQUIRED')
    reliable = QoSProfile(depth=10)
    for topic in (RGB, DEPTH, YOLO, '/luggage/suction_top_domain_v2',
                  '/joint_states', '/uld_occ_observer/receipts', '/luggage/pickup_identity'):
        pubs = node.get_publishers_info_by_topic(topic)
        if len(pubs) != 1:
            raise ValueError('UNIQUE_PUBLISHER_REQUIRED ' + topic)
        requested = reliable if topic in ('/joint_states', '/uld_occ_observer/receipts',
                                           '/luggage/pickup_identity') else qos_profile_sensor_data
        if qos_check_compatible(pubs[0].qos_profile, requested)[0] == QoSCompatibility.ERROR:
            raise ValueError('INCOMPATIBLE_QOS ' + topic)


def summary_timeout(prepare_budget_s, request):
    # Only the initial study builds a manual catalog. Both RPCs reserve 3 s
    # for publishing the evidence summary and returning it to the caller.
    from luggage_msgs.srv import PrepareStudy
    catalog_s = 10. if isinstance(request, PrepareStudy.Request) else 0.
    return prepare_budget_s + catalog_s + 3.


def wait_summary(future, timeout):
    ready = Event()
    future.add_done_callback(lambda _:ready.set())
    if not ready.wait(timeout):
        future.cancel()
        raise TimeoutError('STUDY_SERVICE_TIMEOUT')
    return future.result().result


@contextmanager
def solver(args, record):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from luggage_msgs.srv import PrepareStudy, PrepareStudyCandidate

    node = rclpy.create_node('g10_study_client')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        candidate_service = '/g10/study/prepare_candidate'
        candidate = node.create_client(PrepareStudyCandidate, candidate_service)
        client = node.create_client(PrepareStudy, '/g10/study/prepare')
        if not client.wait_for_service(timeout_sec=args.service_timeout_s):
            raise TimeoutError('未匹配 /g10/study/prepare，请检查服务、DDS 域及 QoS')
        bind_graph(node, client)
        if not candidate.wait_for_service(timeout_sec=args.service_timeout_s):
            raise TimeoutError('STUDY_CANDIDATE_SERVICE_UNAVAILABLE')
        bind_graph(node, candidate, candidate_service)

        def submit(request):
            matching('web', record)
            if isinstance(request, PrepareStudyCandidate.Request):
                target = candidate
                bind_graph(node, target, candidate_service)
            else:
                target = client
                bind_graph(node, target)
            if request.evidence.source_sha256 != record['checkpoint'] or request.evidence.box_sequence != 1:
                raise ValueError('UNEXPECTED_STUDY_SOURCE')
            future = target.call_async(request)
            timeout = summary_timeout(args.prepare_budget_s, request)
            return lambda: wait_summary(future, timeout)

        yield submit
    finally:
        executor.shutdown()
        thread.join()
        node.destroy_node()


def explain_refusal(capture):
    # Keep the diagnostic visible to the polling page without accepting another load.
    reason = capture.diagnostic or '会话已失效，请重新启动首箱复核'
    capture.diagnostic = reason
    print(reason, '按回车退出。', flush=True)
    end = monotonic()+60
    while monotonic()<end and not select.select([sys.stdin], [], [], .1)[0]:
        capture.spin_once()
    raise ValueError(reason)


def run(args, info, web, check):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from operator_session import require_input
    from packing_review.study_web import serve
    from packing_review.study_dashboard import Dashboard
    from study_capture import StudyCapture

    rclpy.init(args=[], signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = rclpy.create_node('g10_study_capture')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        with solver(args, web) as submit, StudyCapture(node, executor, args, info['folder'], submit) as capture:
            if capture.scan.epoch != '2' or capture.scan.baseline_observed_revision <= 0:
                raise ValueError('RESTORED_OBSERVER_REQUIRED')
            _, _, live = capture.ports.identity(monotonic()+args.service_timeout_s)
            if live.map_revision != web['revision'] or live.reset_id != web['checkpoint']:
                raise ValueError('RESTORED_MAP_CHANGED')
            print('首箱只读检查通过，观察位 rad', capture.anchor, '记录', args.out, flush=True)
            if check:
                return
            dashboard = Dashboard(capture, info['run']/'plane-study')
            with serve(web['run'], dashboard):
                print('请核对预扫描、场景、标定与配置。确认已退出手动控制，工具空载、机械臂静止，'
                      '上料区只有首箱，舱内布局未变。未核验请取消。')
                require_input(sys.stdin, 'LOAD-STATIC-1-'+capture.challenge[:8], capture.spin_once, 300)
                view = capture.begin(dict(command='preview', session_id=capture.scan.session_id,
                    challenge_id=capture.challenge, operator_id=args.operator_id, static_confirmed=True,
                    manual_control_exited=True, empty_confirmed=True, operator_confirmed=True))
                if not view.session_id:
                    explain_refusal(capture)
                print(f"请在 http://127.0.0.1:{web['port']} 选择 P3 对应面并确认。按 Ctrl+C 结束复核。", flush=True)
                printed = False
                while True:
                    capture.spin_once()
                    if dashboard.summary and not printed:
                        printed = True
                        report = dict(dashboard.summary[1], session_id=view.session_id, authorized=False)
                        (args.out/'read-only.json').write_text(json.dumps(report, indent=2, allow_nan=False))
                        print('复核结束，不可执行', report, flush=True)
                    if capture.session.read().state == 'WAITING':
                        explain_refusal(capture)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument('box', choices=['1'])
    parser.add_argument('--plane-study', action='store_true', required=True)
    parser.add_argument('--config', type=Path, default=guided.DEFAULT_CONFIG)
    parser.add_argument('--check', action='store_true')
    opts = parser.parse_args()
    config = guided.settings(opts.config)
    if config['candidate_limit'] != 8:
        raise ValueError('G10 选面固定 candidate_limit=8')
    if not opts.check and not sys.stdin.isatty():
        raise ValueError('需要交互终端确认上料')
    installed()
    print('首箱只读选面', config, flush=True)
    info = guided.discover(config)
    guided.check_region(info, config)
    if not info.get('profile'):
        raise ValueError('G10_PROFILE_REQUIRED')
    record = dict(pin(info['folder']), run=str(info['run']))
    matching('local', record)
    web = matching('web', record)
    out = info['run'].parent/datetime.now().strftime('plane-review-%Y%m%d-%H%M%S-%f')
    args = SimpleNamespace(**config, placement_mode='stack', run_dir=info['run'], out=out,
        calibration_sha256=info['calibration'], scene_sha256=info['scene'],
        region=[config['target'][:3],config['target'][3:]])
    run(args, info, web, opts.check)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('只读选面已停止')
    except (OSError, ImportError, ValueError, KeyError, RuntimeError) as error:
        raise SystemExit(f'只读选面停止 {error}') from error
