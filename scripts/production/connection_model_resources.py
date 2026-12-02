"""Bind URDF collision mesh URIs to the actual installed resource bytes."""
import hashlib
from pathlib import Path
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET


def resource_path(uri):
    parsed = urlparse(uri)
    if parsed.scheme == 'package':
        from ament_index_python.packages import get_package_share_directory
        root = Path(get_package_share_directory(parsed.netloc)).resolve()
        path = (root/unquote(parsed.path).lstrip('/')).resolve()
        if not path.is_relative_to(root):
            raise ValueError('MESH_RESOURCE_ESCAPES_PACKAGE')
    elif parsed.scheme == 'file' and parsed.netloc in ('', 'localhost'):
        path = Path(unquote(parsed.path)).resolve()
    elif not parsed.scheme and Path(uri).is_absolute():
        path = Path(uri).resolve()
    else:
        raise ValueError('EXPLICIT_MESH_RESOURCE_URI_REQUIRED:'+uri)
    if not path.is_file():
        raise ValueError('MESH_RESOURCE_MISSING:'+uri)
    return path


def model_resources(urdf):
    # Collision and visual meshes both remain bound, even though only collision
    # meshes affect this experiment. No substitution for a missing resource.
    uris = sorted({item.attrib['filename'] for item in ET.fromstring(urdf).iter('mesh')})
    result = []
    for uri in uris:
        path = resource_path(uri)
        raw = path.read_bytes()
        result.append(dict(uri=uri,sha256=hashlib.sha256(raw).hexdigest(),bytes=len(raw),
                           resolved_at_freeze=str(path)))
    return result


def verify_resources(resources):
    for item in resources:
        raw = resource_path(item['uri']).read_bytes()
        if len(raw) != item['bytes'] or hashlib.sha256(raw).hexdigest() != item['sha256']:
            raise ValueError('FROZEN_MODEL_RESOURCE_MISMATCH:'+item['uri'])
