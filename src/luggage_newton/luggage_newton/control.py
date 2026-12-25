"""Feed one S20 state to controller_manager per 10 ms of acknowledged Newton time."""
from contextlib import contextmanager
import os
from pathlib import Path
import socket
import struct
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import yaml

from .inputs import CONTROLLER_CONFIG, RELEASE, checked, digest
from .operation import robot_description, stop_child

STATE = struct.Struct("=qq12d")
TARGET = struct.Struct("=qq6d")


def update(channel, packet):
    identity = packet["epoch"], packet["sim_ns"]
    state = STATE.pack(*identity, *packet["q"], *packet["dq"])
    if channel.send(state) != len(state):
        raise ConnectionError("state truncated")
    data = channel.recv(TARGET.size + 1)
    if len(data) != TARGET.size:
        raise ConnectionError("controller disconnected or target truncated")
    epoch, ns, *q = TARGET.unpack(data)
    if (epoch, ns) != identity:
        raise ValueError("wrong controller epoch or tick")
    return q


def accelerations(root):
    config = root / "src/elfin_moveit_config/config/joint_limits.yaml"
    limits = yaml.safe_load(config.read_bytes())["joint_limits"]
    axes = [limits[f"elfin_joint{i}"] for i in range(1, 7)]
    if not all(j["has_acceleration_limits"] for j in axes):
        raise ValueError("missing acceleration limit")
    return [j["max_acceleration"] for j in axes]


def description(assets):
    pins = checked(assets / "release.json", RELEASE)["evidence_sha256"]
    fk = checked(assets / "fk/report.json", pins["fk/report.json"])["validation"]
    urdf = assets / "s20.urdf"
    if digest(urdf) != pins["s20.urdf"]:
        raise ValueError("S20 source mismatch")
    robot = ET.fromstring(urdf.read_bytes())
    plugin = robot.find("ros2_control/hardware/plugin")
    if plugin.text != "mock_components/GenericSystem":
        raise ValueError("unexpected starting plugin")
    plugin.text = "luggage_newton/Arm"
    joints = robot.findall("ros2_control/joint")
    if [j.attrib["name"] for j in joints] != fk["joint_order"]:
        raise ValueError("S20 controller joint mismatch")
    positions = fk["poses"]["pickup_observe_sim"]["values"]
    for joint, q in zip(joints, positions, strict=True):
        joint.find("state_interface[@name='position']/param[@name='initial_value']").text = str(q)
    return robot_description(robot, controller=True)


@contextmanager
def manager(assets, output, *, children=None):
    config = Path(get_package_share_directory("elfin_control")) / CONTROLLER_CONFIG
    original = yaml.safe_load(config.read_bytes())
    params = original["controller_manager"]["ros__parameters"]
    params.update(robot_description=description(assets), use_sim_time=True)
    original["elfin_arm_controller"]["ros__parameters"]["use_sim_time"] = True
    path = output / "controllers.yaml"
    path.write_text(yaml.safe_dump(original))
    executable = Path(get_package_prefix("luggage_newton")) / "lib/luggage_newton/newton_manager"
    host, cm = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with host, cm:
        env = dict(os.environ, NEWTON_CONTROL_FD=str(cm.fileno()))
        child = subprocess.Popen([executable, "--ros-args", "--params-file", path],
                                 env=env, pass_fds=(cm.fileno(),))
        cm.close()
        host.settimeout(15)
        try:
            (output / "manager.pid").write_text(str(child.pid))
            yield host
            if children is None:
                host.sendall(b"STOP")
                if child.wait(timeout=5):
                    raise RuntimeError("controller manager exited abnormally")
        finally:
            if children is not None:
                stop_child(children, 'controller_manager', child, lambda: host.sendall(b"STOP"), 5)
            elif child.poll() is None:
                child.terminate()
                host.close()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
