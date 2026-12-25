"""Atlas identity over the exact robot descriptions and their package meshes."""
import hashlib
import json
from pathlib import Path, PurePosixPath
from urllib.parse import urlsplit
import xml.etree.ElementTree as ET


SCHEMA = 'luggage.atlas_model_identity/1'


def _mesh_resource(uri):
    parsed = urlsplit(uri)
    if parsed.scheme != 'package' or parsed.query or parsed.fragment:
        raise ValueError('ATLAS_MESH_REFERENCE_UNSUPPORTED:'+uri)
    package = parsed.netloc
    path = parsed.path.removeprefix('/')
    parts = PurePosixPath(path).parts
    if (package in ('', '.', '..') or not parts or path.startswith('/') or '..' in parts
            or str(PurePosixPath(path)) != path or uri != f'package://{package}/{path}'):
        raise ValueError('ATLAS_RESOURCE_REFERENCE_INVALID')
    return package, path


def _model_resources(urdf):
    root = ET.fromstring(urdf)
    if root.find('.//plugin/parameters') is not None:
        raise ValueError('ATLAS_PARAMETER_REFERENCE_UNSUPPORTED')
    return sorted({_mesh_resource(mesh.attrib['filename']) for mesh in root.iter('mesh')})


def _record(urdf, srdf, resources):
    digest = hashlib.sha256()
    for raw in (SCHEMA.encode(), urdf.encode('utf-8'), srdf.encode('utf-8'),
                json.dumps(resources, sort_keys=True, separators=(',', ':')).encode()):
        digest.update(len(raw).to_bytes(8, 'big'))
        digest.update(raw)
    return dict(schema=SCHEMA, sha256=digest.hexdigest(), resources=resources)


def atlas_model_identity(urdf, srdf, resolve):
    measured = []
    for package, path in _model_resources(urdf):
        resource = Path(resolve(package, path)).resolve(strict=True)
        measured.append(dict(package=package, path=path,
                             sha256=hashlib.sha256(resource.read_bytes()).hexdigest()))
    return _record(urdf, srdf, measured)


def verify_source_model_identity(urdf, srdf, record):
    """Check the frozen record. Runtime admission also measures the installed meshes."""
    if not isinstance(record, dict) or set(record) != {'schema', 'sha256', 'resources'} or record['schema'] != SCHEMA:
        raise ValueError('ATLAS_MODEL_IDENTITY_SCHEMA_UNSUPPORTED')
    resources = record['resources']
    if not isinstance(resources, list):
        raise ValueError('ATLAS_RESOURCE_INVENTORY_MISMATCH')
    for item in resources:
        if not isinstance(item, dict) or set(item) != {'package', 'path', 'sha256'}:
            raise ValueError('ATLAS_RESOURCE_RECORD_INVALID')
        digest = item['sha256']
        if not isinstance(digest, str) or len(digest) != 64 or any(c not in '0123456789abcdef' for c in digest):
            raise ValueError('ATLAS_RESOURCE_DIGEST_INVALID')
    if [(r['package'], r['path']) for r in resources] != _model_resources(urdf):
        raise ValueError('ATLAS_RESOURCE_INVENTORY_MISMATCH')
    if _record(urdf, srdf, resources) != record:
        raise ValueError('ATLAS_SOURCE_MODEL_IDENTITY_MISMATCH')
