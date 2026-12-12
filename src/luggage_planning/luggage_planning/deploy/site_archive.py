"""Durable offline site records. A partial directory is never a published index."""
from hashlib import sha256
import json
import os
from pathlib import Path
from shutil import copyfileobj

from luggage_planning.deploy.site_session import canonical, digest


def read_json(path):
    value = json.loads(path.read_bytes())
    canonical(value)  # Refuse non-finite measurements in any nested payload.
    if not isinstance(value, dict):
        raise ValueError('SITE_OBJECT_REQUIRED')
    return value


def sync_dir(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def publish(path, value):
    temp = path.with_suffix('.pending')
    with temp.open('xb') as stream:
        stream.write(canonical(value) + b'\n')
        stream.flush()
        os.fsync(stream.fileno())
    os.rename(temp, path)
    sync_dir(path.parent)


def _files(root):
    for path in sorted(root.rglob('*')):
        if path.is_symlink() or not (path.is_file() or path.is_dir()):
            raise ValueError('REGULAR_SITE_FILES_REQUIRED')
        if path.is_file():
            yield path.relative_to(root)


def copy_recording(source, target):
    """Keep failed evidence, including the stream prefix and independent references."""
    if target.resolve().is_relative_to(source.resolve()):
        raise ValueError('OUTPUT_INSIDE_RECORDING')
    target.mkdir()
    for name in _files(source):
        dest = target / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        with (source / name).open('rb') as original, dest.open('xb') as copied:
            copyfileobj(original, copied)
            copied.flush()
            os.fsync(copied.fileno())
        sync_dir(dest.parent)


def hashes(root):
    result = {}
    for name in _files(root):
        if name == Path('index.json'):
            continue
        checksum = sha256()
        with (root / name).open('rb') as stream:
            for block in iter(lambda: stream.read(1 << 20), b''):
                checksum.update(block)
        result[str(name)] = checksum.hexdigest()
    return result


def complete(root, result):
    for folder in sorted(root.rglob('*'), reverse=True):
        if folder.is_dir():
            sync_dir(folder)
    body = dict(schema='packing-site-replay-v1', files=hashes(root), result=result)
    publish(root / 'index.json', dict(body, sha256=digest(body)))


def verified_index(root):
    path = root / 'index.json'
    if not path.is_file() or (root / 'failure.json').exists():
        raise ValueError('SITE_EXPORT_INCOMPLETE')
    body = read_json(path)
    expected = body.pop('sha256')
    if (body['schema'] != 'packing-site-replay-v1' or digest(body) != expected
            or hashes(root) != body['files']):
        raise ValueError('SITE_EXPORT_CORRUPT')
    return body['result']
