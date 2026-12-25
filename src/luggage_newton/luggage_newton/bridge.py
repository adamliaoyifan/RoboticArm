"""ROS time for a single isolated, step-driven world."""
from contextlib import ExitStack, nullcontext
import json
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import time

import rclpy
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool


from . import control
from .inputs import RELEASE, digest, fixture, worker_script
from .operation import require_graph_teardown, stop_child
from .session import Session, receive, send
from .step_trace import StepTraceWriter


def stream(node, channel, worker, output, session, limit, controller, scene, dispatch=None, cycle=None,
           sense=None, operation=None, *, children=None):
    paused = dispatch is not None
    target = None
    publisher = node.create_publisher(Clock, "/clock", 100)

    def pause(request, response):
        nonlocal paused
        paused = request.data
        response.success = True
        response.message = str(session.seq)
        return response

    node.create_service(SetBool, "~/pause", pause)
    next_step = 0.
    dt = session.identity["dt_ns"] / 1e9
    with StepTraceWriter(output) as trace:
        while rclpy.ok() and session.seq < limit:
            wait = .02 if paused else max(0., next_step - time.monotonic())
            rclpy.spin_once(node, timeout_sec=wait)
            if worker.poll() is not None or node.count_publishers("/clock") != 1:
                raise RuntimeError("worker disconnected or clock ownership lost")
            if controller is not None and select.select([controller], [], [], 0)[0]:
                raise ConnectionError("unexpected controller data or disconnect")
            if dispatch is not None:
                dispatch()
            if paused or time.monotonic() < next_step:
                continue
            start = time.monotonic()
            channel.settimeout(120 if session.seq == 0 else 2)
            if cycle is not None:
                target = cycle.interlock(target)
                state = session.advance(channel, target, cycle)
            else:
                state = session.advance(channel, target)
            if target is not None:
                state["target"] = target
            target = None
            try:
                if cycle is not None:
                    cycle.observe(state)
                    if hasattr(cycle, 'truth_window'):
                        state['truth_ready'] = cycle.truth_window.observe(state)
                if node.count_publishers("/clock") != 1:
                    raise RuntimeError("clock ownership lost during physical step")
                state["received_ns"] = time.monotonic_ns()
                if scene is not None:
                    hit = scene.inspect(state)
                    state["clearance"] = hit
                    if hit["gap_m"] <= 0:
                        (output / "collision.json").write_text(json.dumps(state, allow_nan=False))
                        raise ValueError(f"motion collision {hit}")
            finally:
                # The worker has already committed this step and its contact reference.
                if "received_ns" not in state:
                    state["received_ns"] = time.monotonic_ns()
                trace.write(state)
            msg = Clock()
            msg.clock.sec, msg.clock.nanosec = divmod(state["sim_ns"], 1000000000)
            publisher.publish(msg)
            if controller is not None and state["sim_ns"] % 10000000 == 0:
                try:
                    target = control.update(controller, state)
                except OSError as error:
                    raise ConnectionError(f'controller disconnected: {error}') from error
            if sense is not None:
                sense(state)
            if operation is not None:
                if operation.poll() is not None:
                    raise RuntimeError('operation graph exited during simulation')
                if (output / 'driver_terminal').exists():
                    break
            if dispatch is None:
                time.sleep(max(0., start + dt - time.monotonic()))
            else:
                next_step = start + dt
    if operation is not None and not (output / 'driver_terminal').exists():
        raise TimeoutError("operation did not finish in the admitted simulation window")
    if children is not None:
        stop_child(children, 'physics', worker, lambda: send(channel, session.packet("stop", session.seq)), 15)
        return
    send(channel, session.packet("stop", session.seq))
    if worker.wait(timeout=15):
        raise RuntimeError("physics worker exited abnormally")


def _finish_children(output, hello, children, worker):
    if 'physics' not in children:
        stop_child(children, 'physics', worker, None, 5)
    pending = output/'child_teardown.tmp'
    pending.write_text(json.dumps(dict(epoch=hello['epoch'], bridge=hello['bridge'], children=children)))
    pending.replace(output/'child_teardown.json')


def run(node, root, output, assets, python, ms, limit, mode, record, sensor_mode=None,
        action="observe", survey=None, boxes=1):
    dynamic = boxes is None
    if mode not in ("clock", "arm", "cycle") or record != "off":
        raise ValueError("unsupported MuJoCo operation")
    if dynamic and (mode != "cycle" or sensor_mode != "both" or action != "start"
                    or os.environ.get("ELFIN_SIM_PICKUP_TRUTH") != "1"):
        raise ValueError("until-saturation requires a started MuJoCo truth cycle")
    info, _ = fixture(assets, ms)
    scene = None
    if mode in ("arm", "cycle"):
        from research.newton_scene.motion_replay import ArmScene
        scene = ArmScene(assets)
    session = Session("carryon-A", time.monotonic_ns(), ms * 1000000)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=.05)
    if node.count_publishers("/clock"):
        raise RuntimeError("foreign clock before launch")
    if mode in ("arm", "cycle") and (
            '/controller_manager/list_controllers' in dict(node.get_service_names_and_types())
            or node.count_publishers('/joint_operation/execute/_action/status')):
        raise RuntimeError("foreign controller or executor before launch")
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with host, child:
        cmd = [python, "-I", "-u", str(worker_script()),
               str(child.fileno()), assets, str(session.identity["epoch"]), str(ms),
               json.dumps(control.accelerations(root) if mode in ("arm", "cycle") else None),
               str(output), "", "mujoco"]
        if mode == "cycle":
            from research.newton_scene.pickup_support import prepare
            info, _ = prepare(assets, output, ms, bodies=boxes, allow_unregistered=True)
            cmd.extend([json.dumps(info), "cycle"])
            (output / "platform.json").write_text(json.dumps(info, indent=2))

        def record_failure(error):
            path = output / 'failure.json'
            if path.exists():
                return
            failure = dict(epoch=session.identity["epoch"], acknowledged=session.seq,
                           pending=None if session.ready else session.seq + 1,
                           monotonic_s=time.monotonic(), timeout_s=host.gettimeout(),
                           error=type(error).__name__, detail=str(error))
            tmp = path.with_suffix('.tmp')
            tmp.write_text(json.dumps(failure))
            tmp.replace(path)

        worker = subprocess.Popen(cmd, pass_fds=(child.fileno(),))
        child.close()
        try:
            host.settimeout(180)
            hello = receive(host)
            session.check(hello, "hello", 0)
            if (hello["release"] != RELEASE
                    or hello["assets_sha256"] != digest(assets / "manifest.json")
                    or hello["loaded"] != info["sha256"]):
                raise ValueError("wrong physics assets")
            if hello["solver"] != "mujoco" or not hello["version"]:
                raise ValueError("wrong physics engine")
            cycle = None
            if mode == "cycle":
                if (hello.get("until_saturation", False) is not dynamic
                        or type(hello["bodies"]) is not int
                        or hello["bodies"] != (1 if dynamic else boxes)):
                    raise ValueError("solver body count differs from the requested scene")
                from .vacuum import Vacuum
                cycle = Vacuum(node, session, host, output, scene, assets, ms, hello)
            hello.update(pid=worker.pid, bridge=os.getpid())
            (output / "hello.json").write_text(json.dumps(hello, indent=2))
            children = {} if dynamic else None
            controller = control.manager(assets, output, children=children) if mode in ("arm", "cycle") else nullcontext()
            with ExitStack() as stack:
                if dynamic:
                    stack.callback(_finish_children, output, hello, children, worker)
                sense = operation = None
                if sensor_mode:
                    from .sensors import sensors
                    if cycle is None or sensor_mode not in ("camera", "lidar", "both"):
                        raise ValueError("sensors need a live carryon")
                    from .operation import frozen_configuration
                    from research.newton_scene.motion_replay import model_inputs
                    from .entity import Cargo
                    from .pickup import PickupServices
                    from luggage_msgs.msg import DetectedLuggage

                    config = frozen_configuration(output / 'operation')
                    scene_config = Path(config['scene_tf_config'])
                    if digest(scene_config) != model_inputs(assets)[1]["scene_sha256"]:
                        raise ValueError("sensor scene differs from solver")
                    cargo = Cargo(hello["epoch"], capacity=boxes)
                    if sensor_mode != "both" and cargo.spawn() != cycle.arrival:
                        raise ValueError("sensor box differs from solver")
                    def exchange(operation, arrival, pending):
                        request = dict(session.packet("entity", session.seq), operation=operation,
                                       arrival=vars(arrival), bodies=[vars(a) for a in pending.bodies])
                        host.settimeout(120)
                        send(host, request)
                        receipt = receive(host)
                        session.check(receipt, "entity_ack", session.seq)
                        if receipt != dict(request, kind="entity_ack"):
                            raise RuntimeError("physical membership mismatch")
                    def commit(op, arrival, pending):
                        if cycle.state is None:
                            return "unavailable arrival"
                        phase = cycle.state["phase"]
                        if op == "spawn":
                            if arrival == cycle.arrival and phase == "PICKUP":
                                pass  # the solver pre-spawns the first arrival
                            elif phase == "RELEASED" and arrival == pending.current:
                                exchange("spawn", arrival, pending)
                                cycle.rebind(arrival)
                            else:
                                return "unsupported physical transition"
                        elif op == "finalize":
                            if arrival != cycle.arrival or phase != "RELEASED":
                                return "unsupported physical transition"
                            exchange("finalize", arrival, pending)
                        else:
                            return "unsupported physical transition"
                        with (output / "cycle_entities.jsonl").open("a") as log:
                            log.write(json.dumps(dict(seq=session.seq, operation=op, arrival=vars(arrival))) + "\n")
                    size_eval = config['eval_declared_size'] == 'true'
                    if size_eval and (sensor_mode != "both" or action != "start"):
                        raise ValueError("NEWTON_DECLARED_SIZE_REQUIRES_STARTED_OPERATION")
                    cycle.pickup = PickupServices(
                        node, cargo, commit, lambda a: DetectedLuggage(id=a.model_name),
                        eval_surface=cycle.surface if size_eval else None)
                    truth = os.environ.get('ELFIN_SIM_PICKUP_TRUTH') == '1'
                    if truth:
                        if sensor_mode != 'both' or action != 'start' or size_eval:
                            raise ValueError('INVALID_TRUTH_MODE')
                        from luggage_sim_runtime.operation_launch import operation_evidence_lifetime_s
                        from .truth_pickup import register
                        register(node, cycle, output, lifetime_s=operation_evidence_lifetime_s(config))
                    sense = stack.enter_context(sensors(node, output, assets, hello, sensor_mode, children=children))
                    if not truth and sensor_mode in ("camera", "both"):
                        from .camera_pipeline import open_camera
                        stack.enter_context(open_camera(output, config, hello["arrival"]))
                    if sensor_mode == "lidar":
                        from .map_pipeline import open_map
                        stack.enter_context(open_map(output, assets, hello["arrival"], config))
                cm = stack.enter_context(controller)
                if sensor_mode == "both":
                    from .operation import open_operation
                    from .vacuum import payload_barrier
                    cycle.barrier, cycle.planning_scene = stack.enter_context(payload_barrier())
                    from luggage_description.runtime_identity import scene_revision_from_path
                    cycle.scene_revision = scene_revision_from_path(str(scene_config))
                    from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
                    cycle.geometry_policy = load_attachment_geometry_policy(config['attachment_geometry_config'])
                    operation = stack.enter_context(open_operation(
                        output / "operation", assets, hello["arrival"], config,
                        epoch=hello['epoch'] if dynamic else None))
                try:
                    stream(node, host, worker, output, session, limit, cm, scene,
                           cycle=cycle, sense=sense, operation=operation, children=children)
                except Exception as error:
                    record_failure(error)
                    raise
            if dynamic:
                require_graph_teardown(output)
        except Exception as exc:
            record_failure(exc)
            raise
        finally:
            host.close()
            if worker.poll() is None:
                worker.terminate()
                try:
                    worker.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    worker.kill()
                    worker.wait()


def main(argv):
    root, output, assets, python, ms, limit, engine, mode, record, *options = argv
    if engine != "mujoco":
        raise ValueError("MuJoCo is the only production physics engine")
    boxes = 1
    if options and options[-1] == "until-saturation":
        options.pop()
        boxes = None
    elif len(options) >= 3 and options[-1].isdecimal():
        boxes = int(options.pop())
    if (len(options) > 3 or ms not in ("5", "10") or int(limit) <= 0
            or boxes is not None and boxes <= 0):
        raise ValueError("invalid simulation arguments")
    rclpy.init(args=[])
    node = rclpy.create_node("newton_world")
    try:
        run(node, Path(root), Path(output), Path(assets), python, int(ms), int(limit), mode,
            record, *options, boxes=boxes)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main(sys.argv[1:])
