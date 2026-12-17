"""One shared live view. Only visible clients keep the LiDAR subscription active."""
import asyncio
import json
import math
import struct
import time

from aiohttp import web
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from previews import SOURCES, lidar_xyz


VIEW_INTERVAL = .12  # Upper bound per shared map reader, independent of browser count.
IDLE_SECONDS = 1.


def encode_grid(height, occupied):
    # Rows grow along container +Y. 0 is missing, 1 is a measured floor at 0 mm.
    grid = np.zeros(height.shape, dtype='<u2')
    valid = occupied & np.isfinite(height)
    grid[valid] = np.clip(np.rint(height[valid] * 1000), 0, 65534) + 1
    return grid.tobytes()


def transform_points(points, transform):
    q, t = transform.rotation, transform.translation
    v = np.array([q.x, q.y, q.z], dtype='f4')
    return points + 2*np.cross(v, np.cross(v, points) + q.w*points) + np.array(
        [t.x, t.y, t.z], dtype='f4')


class LiveScene:
    def __init__(self, dashboard, model, ordered_angles):
        self.dashboard = dashboard
        self.node = dashboard.node
        self.surface = dashboard.surface
        self.prescan = None
        self.model = model
        self.ordered_angles = ordered_angles
        self.subscription = self.listener = self.tf = self.cloud = None
        self.want_cloud = self.want_height = -math.inf
        self.height = b''
        self.key = ''
        self.height_stamp = 0
        self.error = ''
        self.pending = None
        self.next_read = 0.

    def routes(self, app):
        app.router.add_get('/live/model', self.metadata)
        app.router.add_get('/live/mesh', self.mesh)
        app.router.add_get('/live/frame', self.frame)

    async def metadata(self, request):
        g = self.surface.geometry
        reference = self.model.state(self.model.home)
        if self.dashboard.feedback:
            # Only fixed frames are useful without a valid joint sample.
            fixed = ('world', 'container_link', 'elfin_base_link')
            reference = dict(armMissing=True, matrices={
                k: reference['matrices'][k] for k in fixed})
        return web.json_response(dict(**self.model.meta, prescan=self.prescan, shape=self.surface.shape,
            origin=[-g.half_x, -g.half_y, g.floor_z], resolution=self.surface.resolution,
            height=g.height, floorY=g.chamfer.floor_y if g.chamfer else g.half_y,
            reference=reference))

    async def mesh(self, request):
        response = web.Response(body=bytes(self.model.binary), content_type='application/octet-stream')
        response.enable_compression()
        return response

    def receive_cloud(self, msg):
        self.cloud = msg

    def cloud_layer(self, now):
        msg = self.cloud
        if msg is None:
            return '等待过滤点云', '', b''
        stamp = Time.from_msg(msg.header.stamp)
        if not stamp.nanoseconds or not 0 <= now - stamp.nanoseconds <= 2_000_000_000:
            return '点云时间戳过期或超前', '', b''
        frame = msg.header.frame_id
        target = self.surface.geometry.frame_id
        try:
            points = np.frombuffer(lidar_xyz(msg), '<f4').reshape(-1, 3)
            if frame != target:
                # Never attach a wrist scan to the latest pose.
                transform = self.tf.lookup_transform(target, frame, stamp).transform
                points = transform_points(points, transform)
        except TransformException:
            return '等待采集时刻 TF · ' + frame, '', b''
        except ValueError as error:
            return str(error), '', b''
        if not len(points):
            return '无有效点', '', b''
        label = f'{len(points)} 点 · {(now-stamp.nanoseconds)/1e6:.0f} ms'
        return label, str(stamp.nanoseconds), points.astype('<f4', copy=False).tobytes()

    def pose(self, now):
        msg = self.dashboard.current('joints')
        if msg is None:
            return None, '等待关节反馈'
        age = (now-Time.from_msg(msg.header.stamp).nanoseconds)/1e9
        if not -.1 <= age <= 1:
            return None, '关节反馈时间异常'
        if self.node.count_publishers('/joint_states') != 1:
            return None, '关节源不唯一'
        try:
            angles = self.ordered_angles(msg, self.model.names)
        except ValueError as error:
            return None, str(error)
        pose = self.model.state(angles)
        pose['stamp'] = str(Time.from_msg(msg.header.stamp).nanoseconds)
        return pose, f'实时 · {age*1000:.0f} ms'

    def clear_height(self, reason):
        self.key, self.height, self.height_stamp = '', b'', 0
        self.error = reason

    async def update_height(self):
        try:
            height, occupied, lease = await self.surface.grid()
            ident = lease.identity
            if self.dashboard.status().get('occ', {}).get('state') != 'VALID':
                self.clear_height('等待有效地图')
                return
            self.height = encode_grid(height, occupied)
            self.key = f'{ident.epoch}/{ident.map_revision}'
            self.height_stamp = ident.last_integrated_stamp_ns
            self.error = ''
        except (ValueError, asyncio.TimeoutError) as error:
            self.clear_height(str(error) or '高程读取超时')
        finally:
            self.pending = None

    def tick(self, clock):
        if clock > self.want_cloud and self.subscription is not None:
            self.node.destroy_subscription(self.subscription)
            self.listener.unregister()
            self.subscription = self.listener = self.tf = self.cloud = None
        if clock > self.want_height:
            if self.key:
                self.clear_height('')
            return
        if clock < self.next_read or self.pending:
            return
        self.next_read = clock + VIEW_INTERVAL
        # Receipts drive live revisions. The 2 Hz health channel recovers lost receipts.
        latest = self.dashboard.last.get('integrated')
        health = self.dashboard.current('occ')
        if not health:
            self.clear_height('等待 OCC 健康消息')
            return
        info = self.dashboard.status().get('occ', {})
        if info.get('state') != 'VALID':
            self.clear_height(info.get('state', '等待有效地图'))
            return
        epoch = info['epoch']
        revision = info['map_revision']
        if latest and latest.epoch == epoch and latest.map_revision >= revision:
            revision = latest.map_revision
            if self.key == f'{epoch}/{revision}':
                self.height_stamp = latest.last_integrated_stamp_ns
        if self.key and not self.key.startswith(f'{epoch}/'):
            self.clear_height('地图已切换')
        if not self.dashboard.busy and self.key != f'{epoch}/{revision}':
            self.pending = asyncio.create_task(self.update_height())

    async def frame(self, request):
        clock = time.monotonic()
        now = self.node.get_clock().now().nanoseconds
        feedback = self.dashboard.feedback
        pose, reason = feedback.joints(now, clock) if feedback else self.pose(now)
        cloud_info, stamp, points = '已关闭', '', b''
        if request.query.get('cloud') == '1':
            self.want_cloud = clock + IDLE_SECONDS
            if self.subscription is None:
                self.tf = Buffer()
                self.listener = TransformListener(self.tf, self.node)
                self.subscription = self.node.create_subscription(
                    *SOURCES['filtered'], self.receive_cloud, qos_profile_sensor_data)
            cloud_info, stamp, points = self.cloud_layer(now)
            mask = self.dashboard.current('mask')
            if not stamp and mask and 'JOINT_GAP' in mask.data:
                cloud_info = 'JOINT_GAP · 缺少匹配的关节反馈'
        show_height = request.query.get('height') == '1'
        if show_height:
            self.want_height = clock + IDLE_SECONDS
        key = self.key if show_height else ''
        data = self.height if key and key != request.query.get('key') else b''
        age = round((now-self.height_stamp)/1e9, 2) if self.height_stamp and key else None
        header = dict(pose=pose, reason=reason, cloud=cloud_info, stamp=stamp, key=key,
                      error=self.error, age=age, bytes=len(data))
        if feedback:
            header['detection'] = feedback.detection(now, clock)
        # uint32 JSON length, UTF-8 JSON, optional uint16 grid, then float32 XYZ.
        payload = json.dumps(header, ensure_ascii=False, allow_nan=False).encode()
        return web.Response(body=struct.pack('<I', len(payload))+payload+data+points,
                            content_type='application/octet-stream', headers={'Cache-Control':'no-store'})
