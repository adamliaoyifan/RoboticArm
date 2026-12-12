"""Decode the LZF1 payloads carried by Orin sensor_msgs/CompressedImage."""
from array import array
from struct import Struct

import numpy as np
from sensor_msgs.msg import Image, PointCloud2, PointField
import zstandard as zstd

# Only the two deployed wire layouts are accepted.
_HEADER = Struct("<4sII")
_DEPTH = Struct("<IIIBH")
_CLOUD = Struct("<IIIIBBH")
_NAME_LENGTH = Struct("<H")
_FIELD = Struct("<IBI")
_MAX_BYTES = 64 * 1024 * 1024


def _unpack(message, layout, expected_format):
    data = memoryview(message.data)
    if message.format.strip().lower() != expected_format or len(data) < _HEADER.size:
        raise ValueError("invalid Orin compressed sensor format")
    magic, version, size = _HEADER.unpack_from(data)
    if magic != b"LZF1" or version != layout or size >= len(data) - _HEADER.size:
        raise ValueError("unknown or truncated LZF1 envelope")
    offset = _HEADER.size + size
    return data[_HEADER.size:offset], data[offset:]


def _decompress(payload, size):
    if not 0 < size <= _MAX_BYTES or zstd.frame_content_size(payload) not in (-1, size):
        raise ValueError("invalid LZF1 uncompressed size")
    raw = zstd.ZstdDecompressor().decompress(payload, max_output_size=size)
    if len(raw) != size:
        raise ValueError("truncated LZF1 data")
    return raw


def decode_depth(message):
    meta, payload = _unpack(message, 0x10301, "16uc1; zstd")
    if len(meta) < _DEPTH.size:
        raise ValueError("truncated depth header")
    width, height, step, big, length = _DEPTH.unpack_from(meta)
    encoding = bytes(meta[_DEPTH.size:])
    if big or step != width * 2 or length != len(encoding) or encoding != b"16UC1":
        raise ValueError("unsupported depth geometry or encoding")
    raw = _decompress(payload, step * height)
    # This layout stores uint16 differences. Addition wraps at 65536.
    delta = np.frombuffer(raw, dtype="<u2")
    pixels = np.cumsum(delta, dtype="<u2")  # Prediction continues across row boundaries.
    return Image(header=message.header, height=height, width=width, step=step,
                 encoding="16UC1", is_bigendian=0, data=array("B", pixels.tobytes()))


def decode_cloud(message):
    meta, payload = _unpack(message, 0x102, "pointcloud2; zstd")
    if len(meta) < _CLOUD.size:
        raise ValueError("truncated point cloud header")
    height, width, step, size, big, dense, count = _CLOUD.unpack_from(meta)
    if size != width * height * step or big > 1 or dense > 1 or not count:
        raise ValueError("invalid point cloud layout")
    cursor = _CLOUD.size
    fields = []
    field_sizes = (0, 1, 1, 2, 2, 4, 4, 4, 8)
    for _ in range(count):
        if cursor + _NAME_LENGTH.size > len(meta):
            raise ValueError("truncated point field")
        length, = _NAME_LENGTH.unpack_from(meta, cursor)
        cursor += _NAME_LENGTH.size
        if not length or cursor + length + _FIELD.size > len(meta):
            raise ValueError("invalid point field name")
        name = bytes(meta[cursor:cursor + length]).decode("ascii")
        cursor += length
        offset, datatype, elements = _FIELD.unpack_from(meta, cursor)
        cursor += _FIELD.size
        if (not 0 < datatype < len(field_sizes) or not elements
                or offset + field_sizes[datatype] * elements > step):
            raise ValueError("invalid point field layout")
        fields.append(PointField(name=name, offset=offset, datatype=datatype, count=elements))
    if cursor != len(meta):
        raise ValueError("unexpected point field metadata")
    return PointCloud2(header=message.header, height=height, width=width, fields=fields,
                       is_bigendian=bool(big), point_step=step, row_step=step * width,
                       is_dense=bool(dense), data=array("B", _decompress(payload, size)))
