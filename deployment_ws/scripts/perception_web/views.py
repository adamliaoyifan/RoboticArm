"""Read-only display conversions. All 3D coordinates are in metres."""
import cv2
import numpy as np


def pixels(msg):
    if msg.encoding in ('rgb8', 'bgr8'):
        a = np.ndarray((msg.height, msg.width, 3), 'u1', msg.data,
                       strides=(msg.step, 3, 1))
        return a if msg.encoding == 'bgr8' else a[:, :, ::-1]
    if msg.encoding == '16UC1':
        return np.ndarray((msg.height, msg.width), '>u2' if msg.is_bigendian else '<u2',
                          msg.data, strides=(msg.step, 2)).astype('f4') / 1000
    raise ValueError(msg.encoding)


def heat(z, high, valid):
    indices = np.clip(np.nan_to_num(z) * (255 / high), 0, 255).astype('u1')
    out = cv2.applyColorMap(indices, cv2.COLORMAP_TURBO)
    out[~valid] = (27, 21, 13)
    return out


def colored_depth(rgb, depth, info):
    if depth.shape != rgb.shape[:2] or depth.shape != (info.height, info.width):
        raise ValueError('RGB / Depth / K 尺寸不同')
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    if min(fx, fy) <= 0:
        raise ValueError('相机内参无效')
    v, u = np.nonzero(depth[::5, ::5] > 0)
    v, u = v * 5, u * 5
    z = depth[v, u]
    # Display right, forward, up instead of optical right, down, forward.
    return np.column_stack(((u-cx)*z/fx, z, (cy-v)*z/fy)), rgb[v, u, ::-1]


def xyz(msg):
    fields = {f.name: f for f in msg.fields}
    axes = []
    for name in 'xyz':
        f = fields[name]
        dtype = ('>' if msg.is_bigendian else '<') + {7: 'f4', 8: 'f8'}[f.datatype]
        axes.append(np.ndarray((msg.height, msg.width), dtype, msg.data, offset=f.offset,
                               strides=(msg.row_step, msg.point_step)).ravel())
    points = np.column_stack(axes)
    return points[np.isfinite(points).all(1) & np.any(points != 0, axis=1)]


def inside(points, geometry):
    x, y, z = points.T
    keep = ((abs(x) <= geometry.half_x) & (abs(y) <= geometry.half_y)
            & (z >= geometry.floor_z) & (z <= geometry.ceiling_z))
    c = geometry.chamfer
    if c:
        if c.side != 'positive_y':
            raise ValueError('未知倒角方向')
        keep &= y <= np.interp(z, [geometry.floor_z, c.wall_z], [c.floor_y, c.wall_y])
    return points[keep]


def pack(points, colors=None):
    # Each browser record is XYZ float32 and RGBA bytes. Alpha zero selects height color.
    stride = max(1, (len(points)+15999)//16000)
    sample = points[::stride]
    records = np.zeros((len(sample), 4), '<f4')
    records[:, :3] = sample
    if colors is not None:
        rgba = records.view('u1')[:, 12:]
        rgba[:, :3] = colors[::stride]
        rgba[:, 3] = 255
    return records.tobytes()
