"""Resource-content identity for atlas reuse, separate from raw motion identity.

Only the declared Gazebo controller parameter path may relocate. Every other
URDF byte and every SRDF byte is retained. Meshes and controller parameters are
package-anchored dependencies whose actual contents also enter the identity.
No rewritten XML is ever published to the robot or simulator.
"""
import hashlib
import json
from pathlib import Path, PurePosixPath
from urllib.parse import urlsplit
from xml.parsers import expat
import xml.etree.ElementTree as ET


SCHEMA = 'luggage.atlas_model_identity/1'
CONTROLLER = ('elfin_control', 'config/elfin_controllers_sim.yaml')
CONTROL_PLUGIN = ('ign_ros2_control-system', 'ign_ros2_control::IgnitionROS2ControlPlugin')


def _resource_uri(package, path):
    parts = PurePosixPath(path).parts
    if (not package or not path or path.startswith('/') or '..' in parts
            or str(PurePosixPath(path)) != path):
        raise ValueError('ATLAS_RESOURCE_REFERENCE_INVALID')
    return 'package://'+package+'/'+path


def _mesh_resource(uri):
    parsed = urlsplit(uri)
    if parsed.scheme != 'package' or parsed.query or parsed.fragment:
        raise ValueError('ATLAS_MESH_REFERENCE_UNSUPPORTED:'+uri)
    path = parsed.path.removeprefix('/')
    _resource_uri(parsed.netloc, path)
    return parsed.netloc, path


def _model_resources(urdf):
    """Return declared dependencies and exact byte spans allowed to relocate."""
    raw = urdf.encode('utf-8')
    root = ET.fromstring(raw)
    resources = {_mesh_resource(mesh.attrib['filename']) for mesh in root.iter('mesh')}
    spans, stack = [], []
    parser = expat.ParserCreate()

    def start(name, attributes):
        if name == 'parameters' and stack and stack[-1][0] == 'plugin':
            plugin = stack[-1][1]
            if (plugin.get('filename'), plugin.get('name')) != CONTROL_PLUGIN or attributes:
                raise ValueError('ATLAS_PARAMETER_REFERENCE_UNSUPPORTED')
        stack.append((name, attributes, parser.CurrentByteIndex))

    def end(name):
        tag, attributes, began = stack.pop()
        if tag != name:
            raise ValueError('ATLAS_MODEL_XML_INVALID')
        if name != 'parameters' or not stack or stack[-1][0] != 'plugin':
            return
        content_start = raw.index(b'>', began)+1
        content_end = parser.CurrentByteIndex
        text = raw[content_start:content_end].decode('utf-8')
        if '<' in text or '&' in text or text != text.strip():
            raise ValueError('ATLAS_PARAMETER_REFERENCE_INVALID')
        package, path = CONTROLLER
        uri = _resource_uri(package, path)
        suffix = '/'+package+'/share/'+package+'/'+path
        if text != uri and (not Path(text).is_absolute() or not text.endswith(suffix)):
            raise ValueError('ATLAS_PARAMETER_REFERENCE_UNSUPPORTED:'+text)
        resources.add(CONTROLLER)
        spans.append((content_start, content_end, uri, text))

    parser.StartElementHandler = start
    parser.EndElementHandler = end
    parser.ExternalEntityRefHandler = lambda *args: 0
    parser.Parse(raw, True)
    for start, end, uri, _ in reversed(spans):
        raw = raw[:start]+uri.encode('utf-8')+raw[end:]
    return raw, sorted(resources), spans


def _record(urdf, srdf, resources):
    normalized, references, _ = _model_resources(urdf)
    if [(r['package'], r['path']) for r in resources] != references:
        raise ValueError('ATLAS_RESOURCE_INVENTORY_MISMATCH')
    for item in resources:
        if set(item) != {'package', 'path', 'sha256'}:
            raise ValueError('ATLAS_RESOURCE_RECORD_INVALID')
        digest = item['sha256']
        if not isinstance(digest, str) or len(digest) != 64 or any(c not in '0123456789abcdef' for c in digest):
            raise ValueError('ATLAS_RESOURCE_DIGEST_INVALID')
    digest = hashlib.sha256()
    for raw in (SCHEMA.encode(), normalized, srdf.encode('utf-8'),
                json.dumps(resources, sort_keys=True, separators=(',', ':')).encode()):
        digest.update(len(raw).to_bytes(8, 'big'))
        digest.update(raw)
    return dict(schema=SCHEMA, sha256=digest.hexdigest(), resources=resources)


def atlas_model_identity(urdf, srdf, resolve):
    """Measure runtime dependencies via resolve(package, relative_path).

    The controller path in the *runtime* URDF must name the same file that the
    package resolver selected. A reviewed source model can be checked against
    its frozen resource record with verify_source_model_identity instead.
    """
    _, references, spans = _model_resources(urdf)
    measured, resolved = [], {}
    for package, path in references:
        resource = Path(resolve(package, path)).resolve(strict=True)
        resolved[(package, path)] = resource
        measured.append(dict(package=package, path=path,
                             sha256=hashlib.sha256(resource.read_bytes()).hexdigest()))
    for _, _, uri, text in spans:
        if text != uri and Path(text).resolve(strict=True) != resolved[CONTROLLER]:
            raise ValueError('ATLAS_RUNTIME_RESOURCE_PATH_MISMATCH')
    return _record(urdf, srdf, measured)


def verify_source_model_identity(urdf, srdf, record):
    """Verify reviewed source XML against its frozen dependency-content record.

    This proves record consistency, not the files' present contents. Runtime
    reuse additionally measures its own files and compares the complete record.
    """
    if not isinstance(record, dict) or set(record) != {'schema', 'sha256', 'resources'} or record['schema'] != SCHEMA:
        raise ValueError('ATLAS_MODEL_IDENTITY_SCHEMA_UNSUPPORTED')
    if _record(urdf, srdf, record['resources']) != record:
        raise ValueError('ATLAS_SOURCE_MODEL_IDENTITY_MISMATCH')
