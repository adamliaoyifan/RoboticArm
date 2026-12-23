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
from .runtime_audit import check_counts
from .session import Session, receive, send
from .step_trace import StepTraceWriter


def stream(node, channel, worker, output, session, limit, controller, scene, dispatch=None, cycle=None, sense=None, operation=None):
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
    send(channel, session.packet("stop", session.seq))
    if worker.wait(timeout=15):
        raise RuntimeError("physics worker exited abnormally")


def run(node, root, output, assets, python, ms, limit, mode, record, sensor_mode=None,
        action="observe", survey=None, boxes=1, engine="newton"):
    info, kernels = fixture(assets, ms)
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
               str(output), str(output / "contacts.bin") if record == "record" else ""]
        if engine != "newton":
            if engine not in ("mujoco", "isaaclab") or record != "off" or mode == "entities":
                raise ValueError("unsupported physics configuration")
            cmd.append(engine)
        if mode in ("entities", "cycle"):
            from research.newton_scene.pickup_support import prepare
            platform, _ = prepare(assets, output, ms, bodies=boxes if mode == "cycle" else 1,
                                  allow_unregistered=engine == "mujoco")
            cmd.append(json.dumps(platform))
            if mode == "cycle":
                cmd.append("cycle")
                info = platform
                kernels = platform.get("staged_kernels", kernels)
            (output / "platform.json").write_text(json.dumps(platform, indent=2))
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
            if engine == "newton":
                if hello["solver"] != "SolverKamino" or hello["kernels"] != kernels:
                    raise ValueError("wrong Kamino startup receipt")
            elif hello["solver"] != engine or not hello["version"]:
                raise ValueError("wrong physics engine")
            pickup = nullcontext()
            cycle = None
            if mode == "cycle":
                if hello["bodies"] != boxes:
                    raise ValueError("solver body count differs from the requested scene")
                from .vacuum import Vacuum
                cycle = Vacuum(node, session, host, output, scene, assets, ms, hello)
            if mode == "entities":
                from .lifecycle import open_services
                if hello.get("pickup_loaded") != platform["sha256"]:
                    raise ValueError("pickup platform receipt mismatch")
                pickup = open_services(node, session, host, output, info, platform)
            hello.update(pid=worker.pid, bridge=os.getpid())
            (output / "hello.json").write_text(json.dumps(hello, indent=2))
            controller = control.manager(assets, output) if mode in ("arm", "cycle") else nullcontext()
            with ExitStack() as stack:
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
                    cargo = Cargo(hello["epoch"], capacity=hello.get("bodies", 1))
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
                    sense = stack.enter_context(sensors(node, output, assets, hello, sensor_mode))
                    if not truth and sensor_mode in ("camera", "both"):
                        from .camera_pipeline import open_camera
                        stack.enter_context(open_camera(output, config, hello["arrival"]))
                    if sensor_mode == "lidar":
                        from .map_pipeline import open_map
                        stack.enter_context(open_map(output, assets, hello["arrival"], config))
                cm = stack.enter_context(controller)
                dispatch = stack.enter_context(pickup)
                if sensor_mode == "both":
                    from .operation import open_operation
                    from .vacuum import payload_barrier
                    cycle.barrier, cycle.planning_scene = stack.enter_context(payload_barrier())
                    from luggage_description.runtime_identity import scene_revision_from_path
                    cycle.scene_revision = scene_revision_from_path(str(scene_config))
                    from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
                    cycle.geometry_policy = load_attachment_geometry_policy(config['attachment_geometry_config'])
                    operation = stack.enter_context(open_operation(
                        output / "operation", assets, hello["arrival"], config))
                try:
                    stream(node, host, worker, output, session, limit, cm, scene, dispatch, cycle,
                           sense, operation)
                except Exception as error:
                    record_failure(error)
                    raise
            arrivals = 0
            if (output/"entities.jsonl").exists():
                with (output/"entities.jsonl").open() as log:
                    arrivals = sum(json.loads(row)["operation"] == "spawn" for row in log)
            if engine == "newton":
                check_counts(output, hello, arrivals)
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


if __name__ == "__main__":
    root, output, assets, python, ms, limit, engine, mode, record, *options = sys.argv[1:]
    boxes = int(options.pop()) if len(options) >= 3 and options[-1].isdecimal() else 1
    rclpy.init(args=[])
    node = rclpy.create_node("newton_world")
    try:
        run(node, Path(root), Path(output), Path(assets), python, int(ms), int(limit), mode,
            record, *options[:3], boxes=boxes, engine=engine)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
