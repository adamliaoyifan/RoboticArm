"""Bounded ordered transport of measured poses to a local sensor publisher."""
from contextlib import contextmanager, ExitStack
from functools import partial
import os
from pathlib import Path
import socket
import subprocess
import sys

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation
from tf2_ros import StaticTransformBroadcaster
import yaml

from .entity import Arrival
from .operation import stop_child
from .session import receive, send, Session


def static_frames(node, report):
    broadcaster = StaticTransformBroadcaster(node)
    transforms = []
    for name in ("container_link", "pickup_platform_link"):
        matrix = report["frames"][name]
        msg = TransformStamped(child_frame_id=name)
        msg.header.frame_id = "world"
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = (
            float(row[3]) for row in matrix[:3])
        q = msg.transform.rotation
        q.x, q.y, q.z, q.w = Rotation.from_matrix([row[:3] for row in matrix[:3]]).as_quat().tolist()
        transforms.append(msg)
    broadcaster.sendTransform(transforms)
    return broadcaster


def stop(child):
    if child.poll() is None:
        child.terminate()
        try:
            child.wait(timeout=10)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()


@contextmanager
def sensors(node, output, assets, hello, mode, *, children=None):
    from research.newton_scene.motion_replay import model_inputs
    root, report = model_inputs(assets)
    static_frames(node, report)
    config = dict(robot_description=(root / "fk/scene.urdf").read_text(),
                  use_sim_time=True, publish_frequency=100.0)
    params = output / "transforms.yaml"
    params.write_text(yaml.safe_dump({"robot_state_publisher": {"ros__parameters": config}}))
    rsp = Path(get_package_prefix("robot_state_publisher")) / "lib/robot_state_publisher/robot_state_publisher"
    with ExitStack() as stack:
        def supervise(name, process, request, timeout):
            if children is None:
                stack.callback(stop, process)
            else:
                stack.callback(stop_child, children, name, process, request, timeout)

        tf = subprocess.Popen([rsp, "--ros-args", "--params-file", params])
        supervise('robot_state_publisher', tf, tf.terminate, 10)
        workers = []
        for kind in (("camera", "lidar") if mode == "both" else (mode,)):
            parent, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
            stack.enter_context(parent)
            with child:
                command = [sys.executable, "-u", "-m", "luggage_newton.sensors",
                           str(child.fileno()), kind, str(output), str(assets)]
                worker = subprocess.Popen(command, pass_fds=(child.fileno(),), env=dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="4"))
                supervise(kind, worker, partial(send, parent, {"stop": True}), 30)
            parent.settimeout(180)
            send(parent, hello)
            if receive(parent) != {"ready": kind, "epoch": hello["epoch"]}:
                raise RuntimeError("sensor startup failed")
            parent.settimeout(2)
            workers.append((parent, worker, kind))

        spawner = Path(get_package_prefix("controller_manager")) / "lib/controller_manager/spawner"
        controllers = subprocess.Popen([spawner, "joint_state_broadcaster", "elfin_arm_controller",
                                        "--controller-manager-timeout", "60"])
        supervise('controller_spawner', controllers, None, 10)

        def dispatch(state):
            if controllers.poll() not in (None, 0):
                raise RuntimeError("controller activation failed")
            if tf.poll() is not None:
                raise RuntimeError("robot_state_publisher stopped")
            for channel, worker, kind in workers:
                if worker.poll() is not None:
                    raise RuntimeError(f"{kind} stopped")
                if kind == "camera":
                    from .camera import exposure
                    if not exposure(state["sim_ns"], state["dt_ns"]):
                        continue
                try:
                    send(channel, state)
                except OSError as error:
                    raise ConnectionError(f"{kind} stopped: {error}") from error
        yield dispatch
        if children is not None:
            return
        for channel, worker, kind in workers:
            send(channel, {"stop": True})
            if worker.wait(timeout=30):
                raise RuntimeError(f"{kind} publisher failed")


def advance_arrival(current, state):
    """Track the sequential world identity; regressions and skips are stale."""
    arrival = Arrival(**state["arrival"])
    if arrival != current:
        prefix = current.model_name.rsplit("_", 1)[0]
        if (arrival.generation != current.generation + 2
                or arrival.model_name != f"{prefix}_{arrival.generation}"):
            raise ValueError("stale sensor arrival")
        return arrival
    return current


def publish(channel, kind, output, assets):
    from research.packing_newton.sensors.live_scene import LiveScene
    hello = receive(channel)
    session = Session(hello["world"], hello["epoch"], hello["dt_ns"])
    session.check(hello, "hello", 0)
    current = Arrival(**hello["arrival"])
    node = rclpy.create_node("newton_" + kind)
    with ExitStack() as stack:
        stack.callback(node.destroy_node)
        timing = os.environ.get("ELFIN_LIDAR_RAY_TIMING", "midpoint")
        precision = (kind == "lidar" and timing == "per_ray" and
                     os.environ.get("ELFIN_LIDAR_GEOMETRY") == "double")
        scene = LiveScene(assets, fixture=output, precision=precision)
        if kind == "camera":
            from .camera import Camera
            publisher = Camera(node, scene, output)
        else:
            from .lidar import Lidar
            if timing == "per_ray":
                from research.packing_newton.sensors.live_motion import prepare
                prepare(scene)
            publisher = Lidar(node, scene, output, ray_timing=timing)
        stack.callback(publisher.close)
        send(channel, {"ready": kind, "epoch": hello["epoch"]})
        while True:
            state = receive(channel)
            if state == {"stop": True}:
                return
            seq = session.seq + 1
            if kind == "camera":
                from .camera import exposure
                dt = session.identity["dt_ns"]
                while not exposure(seq * dt, dt):
                    seq += 1
            session.check(state, "state", seq)
            current = advance_arrival(current, state)
            session.seq = seq
            publisher.step(state)
            rclpy.spin_once(node, timeout_sec=0.0)


if __name__ == "__main__":
    fd, kind, folder, assets = sys.argv[1:]
    if os.environ.get("ROS_DOMAIN_ID") != "88" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("isolated simulation only")
    rclpy.init(args=[])
    try:
        with socket.socket(fileno=int(fd)) as channel:
            publish(channel, kind, Path(folder), Path(assets))
    finally:
        rclpy.try_shutdown()
