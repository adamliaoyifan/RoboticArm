"""Read original assets from a captured source archive, never today's config."""
import hashlib
import json
from pathlib import Path
import tarfile

import yaml
from ament_index_python.packages import get_package_share_directory

from luggage_planning.eval.operation_record_files import contained_file, digest


def source_member(installed):
    parts = Path(installed).parts
    if 'share' not in parts:
        raise ValueError('CORPUS_INSTALLED_ASSET_PATH_REQUIRED')
    return '/'.join(('src', *parts[parts.index('share')+1:]))


def recorded_assets(root, writer):
    root = Path(root)
    manifest = json.loads(contained_file(root, 'manifest.json').read_bytes())
    launch_raw = contained_file(root, 'runtime/launch.json').read_bytes()
    launch = json.loads(launch_raw)
    build_raw = contained_file(root, 'build_receipt.json').read_bytes()
    build = json.loads(build_raw)
    archive_path = contained_file(root, manifest['source_archive'])
    assets, wire = {}, {}
    with tarfile.open(archive_path) as archive:
        def read(name):
            member = archive.getmember(name)
            if not member.isfile() or member.size > 256*1024*1024:
                raise ValueError('CORPUS_INVALID_ARCHIVE_MEMBER:'+name)
            raw = archive.extractfile(member).read()
            if digest(raw) != build['source_after'].get(name):
                raise ValueError('CORPUS_ARCHIVED_SOURCE_HASH_MISMATCH:'+name)
            return raw
        share = Path(get_package_share_directory('luggage_msgs'))
        for name in sorted(build['source_after']):
            path = Path(name)
            if str(path).startswith('src/luggage_msgs/') and path.suffix in ('.msg', '.srv', '.action'):
                raw = read(name)
                installed = share/Path(*path.parts[2:])
                if not installed.is_file() or installed.read_bytes() != raw:
                    raise ValueError('CORPUS_CURRENT_WIRE_DIFFERS_FROM_CAPTURE:'+name)
                wire[name] = writer.put(raw)
        if not wire:
            raise ValueError('CORPUS_CAPTURED_WIRE_REQUIRED')
        scene_raw = read(source_member(launch['resolved']['scene_tf_config']))
        if hashlib.md5(scene_raw).hexdigest() != launch['scene_revision']:
            raise ValueError('CORPUS_SCENE_REVISION_MISMATCH')
        assets['scene_tf'] = writer.put(scene_raw)
        scene = yaml.safe_load(scene_raw)
        atlas = launch['operation_atlas']['parameters']
        for key in ('atlas_npz', 'atlas_yaml', 'atlas_qualification_file'):
            assets[key] = writer.put(read(source_member(atlas[key])))
    urdf = contained_file(root, 'runtime/robot.urdf').read_bytes()
    srdf = contained_file(root, 'runtime/robot.srdf').read_bytes()
    if digest(urdf+srdf) != launch['model_sha256']:
        raise ValueError('CORPUS_MODEL_MISMATCH')
    assets.update(robot_urdf=writer.put(urdf), robot_srdf=writer.put(srdf))
    provenance = dict(source_run=str(root.resolve()), source_revision=manifest['revision'],
        source_outcome=manifest.get('outcome'), source_capture_complete=manifest['capture_complete'],
        source_missing=manifest.get('missing', []), root_manifest=writer.put(json.dumps(manifest).encode()),
        launch=writer.put(launch_raw), build_receipt=writer.put(build_raw),
        source_archive=writer.put(archive_path.read_bytes()), wire=wire,
        scope='source archive is provenance, not online box geometry or a native permit')
    return launch, scene, assets, provenance
