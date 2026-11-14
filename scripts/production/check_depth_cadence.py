"""Exercise the installed depth ROS node with real paired 15 Hz input, no physics.

This measures conversion/admission throughput, not map fusion or real cameras.
Run with scripts/production/run.sh; use an unused ROS_DOMAIN_ID.
"""
import argparse
from array import array
import copy
import json
from pathlib import Path
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--window-s', type=float, default=60.)
    parser.add_argument('--windows', type=int, default=3)
    parser.add_argument('--rate', type=float, default=15.)
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    args = parser.parse_args()
    if min(args.window_s, args.windows, args.rate, args.width, args.height) <= 0:
        parser.error('positive dimensions, rates and window required')
    folder = args.evidence.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image, CameraInfo, JointState, PointCloud2
    from std_msgs.msg import String
    from ament_index_python.packages import get_package_prefix

    executable = Path(get_package_prefix('luggage_perception'))/'lib/luggage_perception/observer_depth_node.py'
    log = (folder/'node.log').open('w')
    process = subprocess.Popen([str(executable)], stdout=log, stderr=subprocess.STDOUT)
    rclpy.init()
    node = rclpy.create_node('depth_cadence_probe')
    received = dict(measured=set(), admitted=set())
    counters = {}
    def observe(kind, cloud):
        received[kind].add(cloud.header.stamp.sec*10**9+cloud.header.stamp.nanosec)
    subscriptions = [node.create_subscription(PointCloud2, topic,
        lambda msg, key=kind: observe(key, msg), 100) for kind, topic in (
            ('measured', '/luggage/observation/optical_points_measured'),
            ('admitted', '/luggage/observation/optical_points'))]
    def status(message):
        counters.update(json.loads(message.data))
    subscriptions.append(node.create_subscription(String, '/luggage/observation/status', status, 100))
    image_pub = node.create_publisher(Image, '/luggage/preprocessed/camera/depth/image', qos_profile_sensor_data)
    info_pub = node.create_publisher(CameraInfo, '/luggage/preprocessed/camera/depth/camera_info', qos_profile_sensor_data)
    joints_pub = node.create_publisher(JointState, '/joint_states', qos_profile_sensor_data)
    image = Image(height=args.height, width=args.width, encoding='16UC1', step=args.width*2,
                  data=(array('H', [1000])*(args.width*args.height)).tobytes())
    image.header.frame_id = 'camera_depth_optical_frame'
    info = CameraInfo(height=args.height, width=args.width)
    info.k = [600., 0., args.width/2, 0., 600., args.height/2, 0., 0., 1.]
    joints = JointState(name=['elfin_joint%d'%i for i in range(1, 7)],
                        position=[0.]*6, velocity=[0.]*6)
    windows = []
    error = None
    def spin_until(deadline):
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError('DEPTH_NODE_EXITED')
            joints.header.stamp = node.get_clock().now().to_msg()
            joints_pub.publish(joints)
            rclpy.spin_once(node, timeout_sec=min(.01, max(0., deadline-time.monotonic())))
    try:
        deadline = time.monotonic()+10.
        while not (image_pub.get_subscription_count() and info_pub.get_subscription_count()):
            if time.monotonic() >= deadline:
                raise TimeoutError('DEPTH_SUBSCRIPTIONS_NOT_READY')
            spin_until(time.monotonic()+.05)
        spin_until(time.monotonic()+1.)
        for window in range(args.windows):
            stamps = []
            started = time.monotonic()
            for index in range(round(args.window_s*args.rate)):
                spin_until(started+index/args.rate)
                image.header.stamp = node.get_clock().now().to_msg()
                info.header = copy.deepcopy(image.header)
                stamp = image.header.stamp.sec*10**9+image.header.stamp.nanosec
                stamps.append(stamp)
                # Alternate order to exercise both real subscription callbacks.
                publications = ((image_pub, image), (info_pub, info))
                for publisher, message in publications[::1 if index%2 else -1]:
                    publisher.publish(message)
                if index == 0:
                    (folder/f'image_{window}.cdr').write_bytes(serialize_message(image))
                    (folder/f'info_{window}.cdr').write_bytes(serialize_message(info))
            spin_until(started+args.window_s+.5)
            counts = {key: len(values.intersection(stamps)) for key, values in received.items()}
            record = dict(window=window, input_pairs=len(stamps), outputs=counts,
                stamps_ns=stamps, counters=dict(counters),
                passed=all(value/len(stamps) >= .95 for value in counts.values()))
            windows.append(record)
            (folder/f'window_{window}.json').write_text(json.dumps(record, indent=2)+'\n')
    except Exception as failure:
        error = type(failure).__name__+': '+str(failure)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        try:
            process.wait(timeout=10.)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5.)
        log.close()
    passed = error is None and len(windows) == args.windows and all(w['passed'] for w in windows)
    result = dict(passed=passed, error=error, executable=str(executable),
        parameters={key: str(value) if isinstance(value, Path) else value for key, value in vars(args).items()},
        windows=windows, scope='installed ROS conversion and stationary admission; synthetic images',
        capture_complete=True, child_terminal=process.poll() is not None)
    (folder/'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(dict(passed=passed, error=error,
        windows=[{k:v for k,v in w.items() if k != 'stamps_ns'} for w in windows])))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
