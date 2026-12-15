"""Read-only Orin monitor. No device drivers or motion clients."""
import argparse
import asyncio
from collections import defaultdict, deque
from pathlib import Path
import time

from aiohttp import web
import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, JointState
from tf2_ros import Buffer, TransformListener, TransformException
import yaml

from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_msgs.msg import YoloDetections
from snapshot import read_map
from scene import Scene, ordered_angles, project_opening
from views import colored_depth, heat, inside, pack, pixels, xyz

ROOT = Path(__file__).resolve().parents[3]
CAM = '/camera/d555/'
TOPICS = {
    'joints': (JointState, '/joint_states'),
    'rgb': (Image, CAM+'color/image_raw'),
    'depth': (Image, CAM+'aligned_depth_to_color/image_raw'),
    'info': (CameraInfo, CAM+'color/camera_info'),
    'overlay': (Image, '/luggage/semantic/overlay'),
    'yolo': (YoloDetections, '/luggage/semantic/yolo_detections'),
    'raw': (PointCloud2, '/livox/lidar'),
    'masked': (PointCloud2, '/luggage/observation/lidar_points'),
}


def stamp(m):
    return Time.from_msg(m.header.stamp).nanoseconds


def transform(points, tf):
    q, t = tf.rotation, tf.translation
    v = np.array([q.x, q.y, q.z])
    return points + 2*np.cross(v, np.cross(v, points)+q.w*points) + [t.x, t.y, t.z]


def jpeg(image):
    return cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 78])[1].tobytes()


class Monitor:
    def __init__(self, node, geometry, resolution):
        self.node, self.geometry, self.resolution = node, geometry, resolution
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.frames = {k: deque(maxlen=8 if k in ('rgb','depth') else 1) for k in TOPICS}
        self.times = defaultdict(lambda: deque(maxlen=60))
        self.cache = {}
        self.clients = {}
        self.map_busy = False
        self.last_request = -100
        for key, (cls, topic) in TOPICS.items():
            node.create_subscription(cls, topic, lambda msg, k=key: self.receive(k, msg),
                                     qos_profile_sensor_data)

    def receive(self, key, msg):
        self.frames[key].append(msg)
        self.times[key].append(time.monotonic())

    def fresh(self, key):
        return self.frames[key] and time.monotonic()-self.times[key][-1] < 2

    def frame(self, key):
        if not self.fresh(key):
            raise ValueError('等待 '+TOPICS[key][1])
        return self.frames[key][-1]

    async def pose(self, request):
        if self.scene is None:
            return web.json_response({'error': '模型加载失败，请检查启动日志'}, status=503)
        angles = self.scene.home
        live = False
        reason = '等待关节反馈'
        if self.frames['joints']:
            msg = self.frames['joints'][-1]
            age = (self.node.get_clock().now().nanoseconds - stamp(msg)) / 1e9
            try:
                if self.node.count_publishers('/joint_states') != 1:
                    raise ValueError('关节源缺失或不唯一')
                if not -.1 <= age <= 1 or time.monotonic()-self.times['joints'][-1] > 1:
                    raise ValueError('关节时间戳过期或时钟偏差')
                angles = ordered_angles(msg, self.scene.names)
                reason = f'关节反馈 · {age*1000:.0f} ms'
                live = True
            except ValueError as exc:
                reason = str(exc)
        data = self.scene.state(angles)
        data.update(live=live, reason=reason)
        return web.json_response(data, headers={'Cache-Control':'no-store'})

    def render(self, key):
        if key == 'aperture':
            rgb, info = self.frame('rgb'), self.frame('info')
            if not self.scene or not stamp(rgb) or rgb.header.frame_id != info.header.frame_id:
                raise ValueError('等待模型与匹配的相机光学坐标系')
            try:
                tf = self.buffer.lookup_transform(rgb.header.frame_id, 'container_link',
                                                  Time.from_msg(rgb.header.stamp))
            except TransformException:
                raise ValueError('等待图像时刻的 ULD → RGB 光学 TF')
            corners = transform(self.scene.aperture, tf.transform)
            image, count = project_opening(pixels(rgb), corners, info)
            return jpeg(image), '舱口几何投影' if count else '舱口不在视野内'

        if key in ('rgb','depth','overlay'):
            image = pixels(self.frame(key))
            if key == 'depth':
                image = heat(image, 4, image > 0)
            return jpeg(image), f'{image.shape[1]} × {image.shape[0]}'
        if key == 'cloud':
            info = self.frame('info')
            self.frame('depth')
            self.frame('rgb')
            for d in reversed(self.frames['depth']):
                for c in reversed(self.frames['rgb']):
                    if abs(stamp(c)-stamp(d)) <= 5_000_000:
                        points, colors = colored_depth(pixels(c), pixels(d), info)
                        return pack(points, colors), f'{len(points)} 点 · RGB 光轴'
            raise ValueError('等待 RGB 与深度配对 ≤ 5 ms')
        if key in ('raw','uld'):
            source = 'masked' if key == 'uld' and self.fresh('masked') else 'raw'
            msg = self.frame(source)
            points = xyz(msg)
            label = msg.header.frame_id
            if key == 'uld':
                try:
                    tf = self.buffer.lookup_transform(self.geometry.frame_id, label,
                                                      Time.from_msg(msg.header.stamp))
                except TransformException:
                    raise ValueError('等待 TF · '+label+' → '+self.geometry.frame_id)
                points = inside(transform(points, tf.transform), self.geometry)
                label = '自遮挡过滤后' if source == 'masked' else '原始裁剪'
            return pack(points), f'{label} · {len(points)} 点'
        raise ValueError('未知视图')

    async def status(self, request):
        data = {}
        for k in TOPICS:
            a = self.times[k]
            if self.fresh(k) and len(a)>1:
                data[k] = round((len(a)-1)/(a[-1]-a[0]), 1)
        if self.fresh('yolo'):
            data['boxes'] = len(self.frame('yolo').detections)
        return web.json_response(data)

    async def view(self, request):
        key = request.match_info['key']
        age, data, label = self.cache.get(key, (-100, None, ''))
        if time.monotonic()-age > (.22 if key in ('rgb','overlay','depth','aperture') else .65):
            try:
                data, label = self.render(key)
            except ValueError as e:
                return web.json_response({'error': str(e)}, status=409)
            self.cache[key] = time.monotonic(), data, label
        import urllib.parse
        return web.Response(body=data, headers={'X-Details': urllib.parse.quote(label),
                            'Cache-Control': 'no-store'}, content_type=(
                            'image/jpeg' if key in ('rgb','overlay','depth','aperture') else 'application/octet-stream'))

    def call(self, cls, name, **fields):
        # Executed by a worker while the main loop spins ROS callbacks.
        if name not in self.clients:
            self.clients[name] = self.node.create_client(cls, '/uld_occ_observer/'+name)
        client = self.clients[name]
        if not client.wait_for_service(timeout_sec=.5):
            raise ValueError('等待 OCC 服务 · '+name)
        import threading
        done = threading.Event()
        future = client.call_async(cls.Request(**fields))
        future.add_done_callback(lambda _: done.set())
        if not done.wait(3):
            client.remove_pending_request(future)
            raise ValueError(name+' 超时')
        response = future.result()
        if response.status != 'OK':
            raise ValueError(name+' · '+response.status)
        return response

    async def snapshot(self, request):
        if self.map_busy or time.monotonic()-self.last_request < 3:
            return web.json_response({'error':'请稍后重试'}, status=429)
        self.last_request = time.monotonic()
        self.map_busy = True
        try:
            import base64
            image, cloud, label = await asyncio.to_thread(read_map, self.call,
                                                           self.geometry, self.resolution)
            return web.json_response(dict(label=label, high=round(self.geometry.height,3),
                image=base64.b64encode(cv2.imencode('.png', image)[1]).decode(),
                cloud=base64.b64encode(cloud).decode()))
        except Exception as e:
            return web.json_response({'error':str(e)}, status=409)
        finally:
            self.map_busy = False


async def serve(args):
    geometry = descriptor_from_scene_config(yaml.safe_load(args.scene.read_text()))
    resolution = yaml.safe_load(args.observer.read_text())['resolution_m']
    node = rclpy.create_node('perception_web')
    monitor = Monitor(node, geometry, resolution)
    try:
        monitor.scene = Scene(args.scene, yaml.safe_load(args.scene.read_text()))
    except Exception:
        import traceback
        traceback.print_exc()
        monitor.scene = None
    app = web.Application()

    async def scene_asset(request):
        if request.path == '/scene.js':
            return web.FileResponse(Path(__file__).with_name('scene.js'))
        if monitor.scene is None:
            raise web.HTTPServiceUnavailable()
        if request.path == '/scene/meta':
            return web.json_response(monitor.scene.meta)
        response = web.Response(body=bytes(monitor.scene.binary), content_type='application/octet-stream')
        response.enable_compression()
        return response

    app.add_routes([web.get('/scene.js', scene_asset), web.get('/scene/meta', scene_asset),
                    web.get('/scene/mesh', scene_asset), web.get('/scene/state', monitor.pose)])
    async def index(request):
        return web.FileResponse(Path(__file__).with_name('index.html'))
    app.add_routes([web.get('/', index), web.get('/status', monitor.status),
                    web.get('/view/{key}', monitor.view), web.post('/snapshot', monitor.snapshot)])
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    try:
        await web.TCPSite(runner, args.host, args.port).start()
        print(f'http://{args.host}:{args.port}', flush=True)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            await asyncio.sleep(.002)
    finally:
        await runner.cleanup()
        node.destroy_node()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8787)
    parser.add_argument('--scene', type=Path, default=ROOT/'src/luggage_description/config/scene_tf_site_20261210.yaml')
    parser.add_argument('--observer', type=Path, default=ROOT/'src/uld_occ_observer/config/observer.yaml')
    rclpy.init(args=[])
    try:
        asyncio.run(serve(parser.parse_args()))
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
