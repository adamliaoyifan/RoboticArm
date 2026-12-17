"""Read-only Humble web dashboard for the Orin sensor and occupancy pipeline."""
import argparse
import asyncio
from collections import defaultdict, deque
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import time

from aiohttp import web
import cv2
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml

from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.payload_geometry.transforms import rotate_vector
from luggage_msgs.msg import DetectionFrame, YoloDetections
from plan_layer import read_review
from uld_occ_observer.msg import UpdateReceipt
from previews import SOURCES, SurfaceReader, camera_jpeg, lidar_xyz, take_frame

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[2] / 'src'
TOPICS = {
    'joints': (JointState, '/joint_states'),
    'detection': (DetectionFrame, '/luggage/perception/detection_frame'),
    'yolo': (YoloDetections, '/luggage/semantic/yolo_detections'),
    'mask': (String, '/luggage/observation/lidar_status'),
    'occ': (String, '/uld_occ_observer/health'),
    'validity': (String, '/uld_occ_observer/validity'),
    'receipt': (UpdateReceipt, '/uld_occ_observer/receipts'),
}


def live_box(frame, size):
    """Use the measured box centre and directed axes, independent of G10."""
    box = frame.box
    if (not box.height_valid or frame.header.frame_id != 'world'
            or box.header.frame_id not in ('', 'world')):
        return None
    p, q = box.pose.position, box.pose.orientation
    center = [p.x, p.y, p.z]
    rotation = (q.x, q.y, q.z, q.w)
    if not all(map(math.isfinite, center)) or not math.isclose(
            sum(v*v for v in rotation), 1., abs_tol=1e-6):
        return None
    corners = []
    for i in range(8):
        local = [d * (.5 if i & (1 << axis) else -.5) for axis, d in enumerate(size)]
        corners.append([a+b for a, b in zip(center, rotate_vector(rotation, local))])
    return dict(center=center, corners=corners)


class Dashboard:
    def __init__(self, node, surface, feedback=None):
        self.feedback = feedback
        self.node = node
        self.surface = surface
        self.last = {}
        self.arrivals = defaultdict(lambda: deque(maxlen=100))
        self.busy = False
        self.cache = {}
        self.last_request = {}
        for key, (cls, topic) in TOPICS.items():
            qos = qos_profile_sensor_data
            if key == 'validity':
                qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(cls, topic, lambda msg, k=key: self.receive(k, msg), qos)

    def receive(self, key, message):
        if key == 'receipt' and message.status == 'INTEGRATED':
            self.last['integrated'] = message.identity
        self.last[key] = message
        clock = time.monotonic()
        self.arrivals[key].append(clock)
        if self.feedback:
            self.feedback.receive(key, message, clock)

    def current(self, key):
        if self.arrivals[key] and time.monotonic() - self.arrivals[key][-1] < 2:
            return self.last[key]
        return None

    def status(self):
        rates = {}
        for key in ('joints', 'yolo', 'mask', 'receipt'):
            recent = [t for t in self.arrivals[key] if time.monotonic() - t < 2]
            if len(recent) > 1:
                rates[key] = round((len(recent)-1) / (recent[-1]-recent[0]), 1)
        result = dict(domain=os.getenv('ROS_DOMAIN_ID', '0'), rates=rates)
        joints = self.current('joints')
        if joints:
            by_name = dict(zip(joints.name, joints.position))
            names = [f'elfin_joint{i}' for i in range(1, 7)]
            if all(math.isfinite(by_name.get(k, math.nan)) for k in names):
                result['degrees'] = [round(math.degrees(by_name[k]), 1) for k in names]
        yolo = self.current('yolo')
        if yolo and yolo.image_width and yolo.image_height:
            result['yolo'] = dict(width=yolo.image_width, height=yolo.image_height, boxes=[
                dict(rect=[int(v) for v in b.bbox], name=b.prompt, score=round(b.confidence*100), held=b.held)
                for b in yolo.detections if math.isfinite(b.confidence)])
        frame = self.current('detection')
        if frame and frame.pca_valid:
            box = frame.box
            size = [box.width, box.depth, box.height if box.height_valid else None]
            if all(math.isfinite(v) and v > 0 for v in size if v is not None):
                result['measured'] = size
                geometry = live_box(frame, size)
                if geometry:
                    result['liveBox'] = geometry
        mask = self.current('mask')
        if mask:
            result['mask'] = mask.data.partition('reason=')[2].split(' slices=')[0][:100]
        receipt = self.current('receipt')
        if receipt:
            result['receipt'] = dict(status=receipt.status, queue=round(receipt.queue_ms),
                                     fusion=round(receipt.fusion_ms))
        msg = self.current('occ')
        if msg:
            try:
                state = yaml.safe_load(msg.data)
                result['occ'] = {k: int(state[k]) for k in
                                 ('epoch','map_revision','integrated','waiting','queue_rejected')}
                stamp = int(state['last_integrated_stamp_ns'])
                if stamp:
                    result['occ']['age'] = round((self.node.get_clock().now().nanoseconds-stamp)/1e9, 1)
                if 'validity' in self.last:
                    validity = json.loads(self.last['validity'].data)
                    if validity['epoch'] == state['epoch']:
                        result['occ']['state'] = validity['state']
            except (KeyError, TypeError, ValueError, yaml.YAMLError):
                result['occ'] = {'state': '格式错误'}
        return result

    async def report(self, request):
        return web.json_response(self.status(), headers={'Cache-Control': 'no-store'})

    async def preview(self, request):
        key = request.match_info['key']
        if key not in SOURCES and key != 'surface':
            raise web.HTTPNotFound()
        # Bound work across all tabs, and share recent camera frames.
        now = time.monotonic()
        if key in self.cache and now - self.cache[key][0] < 1:
            return web.Response(**self.cache[key][1])
        cooldown = 3 if key == 'surface' else 1
        if self.busy or now - self.last_request.get(key, -10) < cooldown:
            return web.json_response({'error': '正在取样或请求过快，请稍后再试'}, status=429)
        self.busy = True
        self.last_request[key] = now
        try:
            headers = {'Cache-Control': 'no-store'}
            if key == 'surface':
                data, lease = await self.surface.read()
                mime = 'image/png'
                headers.update({'X-Revision': str(lease.identity.map_revision),
                                'X-Epoch': str(lease.identity.epoch),
                                'X-Age': str(round(lease.age_ns/1e9, 1)),
                                'X-Stale': str(int(lease.stale)),
                                'X-Height': str(round(self.surface.geometry.height, 3))})
            else:
                frame = await take_frame(self.node, key)
                if key in ('filtered', 'lidar'):
                    data, mime = lidar_xyz(frame), 'application/octet-stream'
                    if not data:
                        raise ValueError('扫描没有有效点')
                else:
                    data, mime = camera_jpeg(frame), 'image/jpeg'
            response = dict(body=data, content_type=mime, headers=headers)
            if key != 'surface':
                self.cache[key] = (time.monotonic(), response)
            return web.Response(**response)
        except asyncio.TimeoutError:
            return web.json_response({'error': '读取超时，请检查数据源'}, status=504)
        except (ValueError, cv2.error) as error:
            return web.json_response({'error': str(error)}, status=409)
        finally:
            self.busy = False


def load_live(args, app, *, study=False):
    import sys
    sys.path.insert(0, str(HERE.parent))
    from perception_web.scene import Scene, ordered_angles
    from live_scene import LiveScene

    config = yaml.safe_load(args.scene.read_text())
    geometry = descriptor_from_scene_config(config)
    model = Scene(args.scene, config)
    resolution = yaml.safe_load(args.observer.read_text())['resolution_m']
    node = rclpy.create_node('study_live' if study else 'orin_web_lite',
                             enable_rosout=False, start_parameter_services=False)
    feedback = None
    if study:
        from study_feedback import StudyFeedback
        feedback = StudyFeedback(node, TOPICS, model, ordered_angles, live_box)
    dashboard = Dashboard(node, SurfaceReader(node, geometry, resolution), feedback)
    live = LiveScene(dashboard, model, ordered_angles)
    if args.prescan:
        from base64 import b64encode
        import numpy as np
        from packing_review.report import archived_map
        from live_scene import encode_grid
        identity, step, height = archived_map(args.prescan, args.scene)
        if (identity['geometry_hash'] != geometry.geometry_hash or step != resolution
                or height.shape != dashboard.surface.shape):
            raise ValueError('预扫描几何或分辨率不匹配')
        live.prescan = dict(epoch=identity['epoch'], revision=identity['map_revision'],
            grid=b64encode(encode_grid(height, np.isfinite(height))).decode())
    live.routes(app)
    return live


async def spin(live):
    # ROS callbacks and HTTP handlers share a thread.
    while rclpy.ok():
        rclpy.spin_once(live.node, timeout_sec=0)
        live.tick(time.monotonic())
        await asyncio.sleep(.003 if live.subscription else .006)


async def serve(args):
    app = web.Application()
    live = load_live(args, app)
    dashboard = live.dashboard
    scene_hash = sha256(args.scene.read_bytes()).hexdigest()

    async def boxes(request):
        data = dashboard.status()
        review = read_review(Path.home()/'robotarm_bags', scene_hash, args.review)
        return web.json_response(dict(yolo=data.get('yolo'), measured=data.get('measured'),
                                      liveBox=data.get('liveBox'), review=review), headers={'Cache-Control': 'no-store'})

    app.router.add_get('/live/boxes', boxes)

    async def asset(request):
        name = {'/': 'world.html', '/dashboard': 'index.html'}.get(request.path, request.path[1:])
        return web.FileResponse(HERE / name,
                                headers={'Cache-Control': 'no-cache'})

    for path in ('/', '/dashboard', '/dashboard.js', '/style.css', '/world.js', '/render.js'):
        app.router.add_get(path, asset)
    app.router.add_get('/status', dashboard.report)
    app.router.add_post('/preview/{key}', dashboard.preview)
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    try:
        await web.TCPSite(runner, args.host, args.port).start()
        print(f'http://{args.host}:{args.port}  ROS_DOMAIN_ID={os.getenv("ROS_DOMAIN_ID","0")}', flush=True)
        await spin(live)
    finally:
        await runner.cleanup()
        live.node.destroy_node()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prescan', type=Path, help='静态预扫描或历史导出目录，仅显示')
    parser.add_argument('--review', type=Path, help='指定 G10 复核输出目录，默认跟随最新一箱')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8789)
    parser.add_argument('--scene', type=Path, default=SRC/'luggage_description/config/scene_tf_site_20261210.yaml')
    parser.add_argument('--observer', type=Path, default=SRC/'uld_occ_observer/config/observer.yaml')
    parser.add_argument('--plane-study', action='store_true', help='只读选面会话，仅限 127.0.0.1')
    options = parser.parse_args()
    cv2.setNumThreads(1)
    if options.plane_study:
        if options.host != '127.0.0.1' or not options.prescan:
            parser.error('--plane-study requires --prescan and --host 127.0.0.1')
        import sys
        sys.path.insert(0, str(HERE.parent))
        from packing_review.study_web import open_backend
        from study_web import create_app
        with open_backend(options) as backend:
            web.run_app(create_app(backend, options), host=options.host, port=options.port, access_log=None)
        sys.exit(0)
    rclpy.init(args=[])
    try:
        asyncio.run(serve(options))
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
