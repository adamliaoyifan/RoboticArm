"""Real installed scene-manager RPC controls, synthetic receiver; no simulator."""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

CASES = ('healthy', 'delayed_probe', 'absent_probe', 'unconfirmed_apply', 'rejected_apply', 'wrong_geometry')


def run_case(name, output):
    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.serialization import serialize_message
    from ament_index_python.packages import get_package_prefix
    from moveit_msgs.msg import PlanningScene, CollisionObject
    from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene
    from luggage_msgs.srv import SyncStaticScene
    from luggage_description.scene_tf_config_utils import resolve_scene_tf_config_path, load_scene_tf_config
    from luggage_planning.motion.planning_scene_client import build_collision_object, set_acm_pair, acm_pair_allowed
    from luggage_planning.motion.static_workspace import required_static_object_ids
    import luggage_planning.motion.static_scene_sync as implementation
    workspace = Path.cwd()
    assert Path(implementation.__file__).resolve().is_relative_to(workspace/'install-production')
    output.mkdir(parents=True, exist_ok=False)
    began = time.monotonic()
    rows = []
    counts = dict(get=0, apply=0, sync=0)
    lock = threading.Lock()
    world = PlanningScene()
    world.world.collision_objects = [build_collision_object('unrelated_control', [4.,4.,4.], [0.,0.,0.,1.], [.1,.1,.1], 'world', CollisionObject.ADD)]
    set_acm_pair(world.allowed_collision_matrix, 'foreign_a', 'foreign_b', True)
    rclpy.init()
    node = rclpy.create_node('static_sync_receiver_control')
    group = ReentrantCallbackGroup()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    def record(method, number, phase, message):
        path = output/f'{method}{number:02d}.{phase}.cdr'
        path.write_bytes(serialize_message(message))
        with lock:
            rows.append(dict(method=method,number=number,phase=phase,
                             elapsed_s=time.monotonic()-began,path=path.name))

    def get(request, response):
        with lock:
            counts['get'] += 1
            number = counts['get']
        record('get', number, 'request', request)
        if name == 'absent_probe':
            time.sleep(5.)
        elif name == 'delayed_probe' and number == 1:
            time.sleep(2.2)
        with lock:
            response.scene = copy.deepcopy(world)
        record('get', number, 'response', response)
        return response

    def apply(request, response):
        nonlocal world
        with lock:
            counts['apply'] += 1
            number = counts['apply']
        record('apply', number, 'request', request)
        if name != 'rejected_apply':
            with lock:
                objects = {obj.id:obj for obj in world.world.collision_objects}
                for obj in request.scene.world.collision_objects:
                    if obj.operation == CollisionObject.REMOVE:
                        objects.pop(obj.id, None)
                    else:
                        objects[obj.id] = copy.deepcopy(obj)
                world.world.collision_objects = list(objects.values())
                if request.scene.allowed_collision_matrix.entry_names:
                    world.allowed_collision_matrix = copy.deepcopy(request.scene.allowed_collision_matrix)
                if name == 'wrong_geometry':
                    world.world.collision_objects = [obj for obj in world.world.collision_objects if obj.id == 'unrelated_control']
        response.success = name != 'rejected_apply'
        if name == 'unconfirmed_apply':
            time.sleep(4.)  # apply happened; ACK arrives after the entire 3s budget.
        record('apply', number, 'response', response)
        return response

    node.create_service(GetPlanningScene, '/get_planning_scene', get, callback_group=group)
    node.create_service(ApplyPlanningScene, '/apply_planning_scene', apply, callback_group=group)
    client = node.create_client(SyncStaticScene, '/scene_manager/sync_static_scene', callback_group=group)
    config_path = resolve_scene_tf_config_path(None)
    config = load_scene_tf_config(config_path)
    executable = Path(get_package_prefix('luggage_planning'))/'lib/luggage_planning/scene_manager_node.py'
    command = [str(executable),'--ros-args','-p','auto_sync:=false','-p','static_sync_timeout_s:=3.0',
               '-p','scene_tf_config:='+str(config_path)]
    (output/'command.json').write_text(json.dumps(dict(argv=command,domain=os.environ['ROS_DOMAIN_ID'],
        implementation=implementation.__file__,synthetic_receiver=True,production_budget_s=30.,control_budget_s=3.),indent=2)+'\n')
    child = None
    responses = []
    log = (output/'scene_manager.log').open('w')
    failure = None
    try:
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        assert client.wait_for_service(timeout_sec=6.), 'scene manager unavailable'
        def sync():
            counts['sync'] += 1
            number = counts['sync']
            request = SyncStaticScene.Request()
            record('sync', number, 'request', request)
            sent = time.monotonic()
            future = client.call_async(request)
            done = threading.Event()
            future.add_done_callback(lambda _:done.set())
            assert done.wait(6.), 'sync response deadline'
            response = future.result()
            record('sync', number, 'response', response)
            responses.append(dict(success=response.success,message=response.message,elapsed_s=time.monotonic()-sent))
            return response
        first = sync()
        if name == 'healthy':
            assert first.success and counts['apply'] == 1, responses
        elif name == 'delayed_probe':
            assert not first.success and first.message == 'SYNC_STATIC_PROBE_NOT_READY' and counts['apply'] == 0
            assert sync().success and counts['apply'] == 1
        elif name == 'absent_probe':
            assert not first.success and first.message == 'SYNC_STATIC_PROBE_NOT_READY' and counts['apply'] == 0
        else:
            prefix = 'SYNC_STATIC_VERIFY_FAILED:' if name == 'wrong_geometry' else 'SYNC_STATIC_WRITE_UNCONFIRMED:'
            assert not first.success and first.message.startswith(prefix), responses
            assert not sync().success and counts['apply'] == 1, counts
        if name in ('healthy','delayed_probe'):
            ids = {obj.id for obj in world.world.collision_objects}
            assert required_static_object_ids(config).issubset(ids) and 'unrelated_control' in ids
            assert acm_pair_allowed(world.allowed_collision_matrix,'foreign_a','foreign_b')
        assert max(row['elapsed_s'] for row in responses) < 3.7, responses
    except Exception as error:
        failure = repr(error)
    finally:
        if child is not None and child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                child.kill(); child.wait(timeout=2.)
        log.close()
        executor.shutdown(timeout_sec=6.)
        spinner.join(timeout=1.)
        node.destroy_node()
        rclpy.shutdown()
        (output/'events.json').write_text(json.dumps(rows,indent=2)+'\n')
        elapsed = time.monotonic()-began
        report = dict(case=name,passed=failure is None,reason=failure,counts=counts,responses=responses,
                      elapsed_s=elapsed,within_case_budget=elapsed<15.,child_stopped=child is None or child.poll() is not None)
        report['passed'] = report['passed'] and report['within_case_budget'] and report['child_stopped']
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return 0 if report['passed'] else 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case',choices=CASES)
    args = parser.parse_args()
    if args.case:
        return run_case(args.case,args.output)
    args.output.mkdir(parents=True,exist_ok=False)
    started = time.monotonic()
    rows = []
    for index, name in enumerate(CASES):
        command = [sys.executable,str(Path(__file__).resolve()),'--output',str(args.output/name),'--case',name]
        with (args.output/(name+'.log')).open('w') as log:
            result = subprocess.run(command, env=dict(os.environ,ROS_DOMAIN_ID=str(208+index)),
                stdout=log,stderr=subprocess.STDOUT,timeout=18.)
        summary = args.output/name/'summary.json'
        rows.append(dict(case=name,exit_code=result.returncode,
                         summary=json.loads(summary.read_text()) if summary.exists() else None))
    report = dict(passed=all(row['exit_code']==0 and row['summary']['passed'] for row in rows),
                  elapsed_s=time.monotonic()-started,cases=rows)
    report['passed'] = report['passed'] and report['elapsed_s'] < 180.
    (args.output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
