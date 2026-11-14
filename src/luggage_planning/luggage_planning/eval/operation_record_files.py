"""Bounded, hash-checked files for offline operation evidence. No ROS graph."""
import gzip
import hashlib
import json
from pathlib import Path


MAX_RECORD_BYTES = 256*1024*1024
MAX_CORPUS_BYTES = 2*1024*1024*1024


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def contained_file(root, name):
    root = Path(root).resolve()
    path = (root/name).resolve()
    if not path.is_relative_to(root) or not path.is_file():
        raise ValueError('CORPUS_FILE_MISSING_OR_ESCAPES_ROOT:'+str(name))
    return path


def boundary_bytes(folder, row):
    stored = contained_file(folder, row['file']).read_bytes()
    if row.get('stored_sha256') and digest(stored) != row['stored_sha256']:
        raise ValueError('CORPUS_STORED_HASH_MISMATCH:'+row['file'])
    encoding = row.get('encoding', 'raw')
    if encoding not in ('raw', 'gzip'):
        raise ValueError('CORPUS_UNKNOWN_ENCODING')
    if encoding == 'gzip':
        import io
        with gzip.GzipFile(fileobj=io.BytesIO(stored)) as stream:
            raw = stream.read(MAX_RECORD_BYTES+1)
    else:
        raw = stored
    if len(raw) > MAX_RECORD_BYTES:
        raise ValueError('CORPUS_RECORD_BYTE_LIMIT')
    if digest(raw) != row['sha256'] or len(raw) != row['bytes']:
        raise ValueError('CORPUS_RAW_HASH_OR_SIZE_MISMATCH:'+row['file'])
    return raw


class CorpusWriter:
    """Content-addressed compressed inputs; identical captures share storage."""
    def __init__(self, folder):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=False)
        (self.folder/'objects').mkdir()
        self.files = {}
        self.stored_bytes = 0

    def put(self, raw):
        if len(raw) > MAX_RECORD_BYTES:
            raise ValueError('CORPUS_RECORD_BYTE_LIMIT')
        sha = digest(raw)
        name = 'objects/'+sha+'.gz'
        if name not in self.files:
            stored = gzip.compress(raw, compresslevel=1, mtime=0)
            if self.stored_bytes+len(stored) > MAX_CORPUS_BYTES:
                raise ValueError('CORPUS_TOTAL_BYTE_LIMIT')
            (self.folder/name).write_bytes(stored)
            self.files[name] = dict(file=name, bytes=len(raw), sha256=sha,
                encoding='gzip', stored_bytes=len(stored), stored_sha256=digest(stored))
            self.stored_bytes += len(stored)
        return dict(artifact=name, sha256=sha)

    def finish(self, result):
        result.update(files=self.files, stored_bytes=self.stored_bytes)
        raw = json.dumps(result, sort_keys=True, indent=2).encode()+b'\n'
        (self.folder/'manifest.json').write_bytes(raw)
        (self.folder/'manifest.sha256').write_text(digest(raw)+'\n')


def verify_corpus(folder):
    folder = Path(folder)
    raw = contained_file(folder, 'manifest.json').read_bytes()
    if digest(raw) != contained_file(folder, 'manifest.sha256').read_text().strip():
        raise ValueError('CORPUS_MANIFEST_HASH_MISMATCH')
    result = json.loads(raw)
    if result['schema'] != 'joint-operation-corpus/1' or result['native_replay'] != 'not_run':
        raise ValueError('CORPUS_SCHEMA_OR_CLAIM_MISMATCH')
    for name, row in result['files'].items():
        if name != row['file']:
            raise ValueError('CORPUS_FILE_INDEX_MISMATCH')
        boundary_bytes(folder, row)
    def references(value):
        if isinstance(value, dict):
            if 'artifact' in value:
                row = result['files'].get(value['artifact'])
                if row is None or row['sha256'] != value['sha256']:
                    raise ValueError('CORPUS_UNBOUND_ARTIFACT')
            for child in value.values(): references(child)
        elif isinstance(value, list):
            for child in value: references(child)
    references(result)
    return dict(valid=True, cases=len(result['cases']), strata=len(result['strata']),
                files=len(result['files']), native_replay='not_run')
