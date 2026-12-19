"""Single-frame previews. Never subscribe to raw streams between requests."""
import asyncio
import math
import time

import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from uld_occ_observer.srv import GetSnapshot, ReadSurface, ReleaseSnapshot

CAM = '/camera/d555/'
SOURCES = {
    'rgb': (Image, CAM + 'color/image_raw'),
    'overlay': (Image, '/luggage/semantic/overlay'),
    'depth': (Image, CAM + 'aligned_depth_to_color/image_raw'),
    'lidar': (PointCloud2, '/livox/lidar'),
    'filtered': (PointCloud2, '/luggage/observation/lidar_points'),
}


async def take_frame(node, key):
    cls, topic = SOURCES[key]
    frame = asyncio.get_running_loop().create_future()

    def receive(msg):
        if not frame.done():
            frame.set_result(msg)

    sub = node.create_subscription(cls, topic, receive, qos_profile_sensor_data)
    try:
        return await asyncio.wait_for(frame, 3)
    finally:
        node.destroy_subscription(sub)


def heat(values, high, occupied):
    index = np.clip(values * (255 / high), 0, 255).astype('u1')
    image = cv2.applyColorMap(index, cv2.COLORMAP_TURBO)
    image[~occupied] = (44, 31, 18)
    return image


def camera_jpeg(msg):
    # Sample before converting depth to float or encoding the JPEG.
    stride = max(1, math.ceil(msg.width / 720))
    if msg.encoding == '16UC1':
        raw = np.ndarray((msg.height, msg.width), '>u2' if msg.is_bigendian else '<u2',
                         msg.data, strides=(msg.step, 2))[::stride, ::stride]
        image = heat(raw.astype('f4') / 1000, 4, raw != 0)
    elif msg.encoding in ('rgb8', 'bgr8'):
        image = np.ndarray((msg.height, msg.width, 3), 'u1', msg.data,
                           strides=(msg.step, 3, 1))[::stride, ::stride]
        if msg.encoding == 'rgb8':
            image = image[:, :, ::-1]
    else:
        raise ValueError('不支持的图像格式 ' + msg.encoding)
    return cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()


def lidar_xyz(msg):
    # Sample the native layout, including organized rows with padding.
    fields = {f.name: f for f in msg.fields}
    count = msg.width * msg.height
    if not count:
        return b''
    rows, cols = np.divmod(np.arange(0, count, math.ceil(count / 3000)), msg.width)
    axes = []
    for axis in 'xyz':
        f = fields.get(axis)
        if not f or f.datatype not in (7, 8):
            raise ValueError('需要浮点 XYZ 点云')
        dtype = ('>' if msg.is_bigendian else '<') + ('f4' if f.datatype == 7 else 'f8')
        a = np.ndarray((msg.height, msg.width), dtype, msg.data, offset=f.offset,
                       strides=(msg.row_step, msg.point_step))
        axes.append(a[rows, cols])
    points = np.column_stack(axes).astype('<f4')
    return points[np.isfinite(points).all(1) & np.any(points != 0, axis=1)].tobytes()


class SurfaceReader:
    """One immutable lease per request, no voxel pages or planning writes."""
    def __init__(self, node, geometry, resolution):
        self.geometry = geometry
        self.resolution = resolution
        self.shape = tuple(math.ceil(d / resolution) for d in (geometry.width, geometry.length))
        self.clients = {srv: node.create_client(srv, '/uld_occ_observer/' + name)
                        for srv, name in [(GetSnapshot, 'get_snapshot'), (ReadSurface, 'read_surface'),
                                          (ReleaseSnapshot, 'release_snapshot')]}

    async def call(self, srv, **args):
        client = self.clients[srv]
        if not client.service_is_ready():
            raise ValueError('OCC 服务尚未就绪')
        future = client.call_async(srv.Request(**args))
        deadline = time.monotonic() + 3
        while not future.done():
            if time.monotonic() > deadline:
                client.remove_pending_request(future)
                raise asyncio.TimeoutError()
            await asyncio.sleep(.002)
        result = future.result()
        if result.status != 'OK':
            raise ValueError(result.status)
        return result

    async def read(self):
        height, occupied, lease = await self.grid()
        image = heat(height[::-1], self.geometry.height, occupied[::-1])
        return cv2.imencode('.png', image)[1].tobytes(), lease

    async def grid(self):
        lease = await self.call(GetSnapshot, max_age_ms=2000, allow_stale=True)
        try:
            if lease.identity.geometry_hash != self.geometry.geometry_hash:
                raise ValueError('ULD 场景不一致')
            height = np.zeros(self.shape, 'f4')
            occupied = np.zeros(self.shape, bool)
            cursor = 0
            while True:
                page = await self.call(ReadSurface, handle=lease.handle, cursor=cursor, limit=65536)
                if (lease.validity.state != 'VALID' or page.validity.state != 'VALID'
                        or page.validity.generation != lease.validity.generation
                        or page.identity != lease.identity):
                    raise ValueError('快照已失效')
                x, y = np.asarray(page.x), np.asarray(page.y)
                if (not len(x) or (x < 0).any() or (y < 0).any()
                        or (x >= self.shape[1]).any() or (y >= self.shape[0]).any()):
                    raise ValueError('地图尺寸与栅格配置不符')
                occupied[y, x] = page.has_occupied
                height[y, x] = np.asarray(page.top_z) - self.geometry.floor_z
                cursor += len(x)
                if page.done:
                    break
                if page.next_cursor != cursor or cursor >= height.size:
                    raise ValueError('高程分页错误')
            if cursor != height.size:
                raise ValueError('高程图不完整')
            return height, occupied, lease
        finally:
            await self.call(ReleaseSnapshot, handle=lease.handle)


def study_detection(data):
    """Keep the frozen RGB with its own acquisition metadata. Never sample live."""
    from base64 import b64encode
    return dict(rgb=b64encode(data['rgb_jpeg']).decode(), detection=data['detection'])
