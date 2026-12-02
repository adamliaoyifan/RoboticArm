"""Explicit read-only semantic asset deployment and installed readiness checks.

Worktrees omit large ignored assets. A build may bind an explicitly supplied
source package through links, with a content inventory. Never download weights,
replace an existing target, or infer a source from another workspace.
"""
import argparse
import hashlib
import json
from pathlib import Path

REQUIRED = (
    'vendor/clip_pkg/clip/__init__.py',
    'vendor/clip_pkg/clip/bpe_simple_vocab_16e6.txt.gz',
    'vendor/clip_models/ViT-B-32.pt',
    'vendor/deps/ftfy/__init__.py',
    'vendor/deps/regex/__init__.py',
    'vendor/deps/wcwidth/__init__.py',
    'models/yolov8s-world.pt',
)
LINKS = (
    ('vendor/clip_pkg', 'vendor/clip_pkg'),
    ('vendor/clip_models', 'vendor/clip_models'),
    ('vendor/deps', 'vendor/deps'),
    ('models/yolov8s-world.pt', 'yolov8s-world.pt'),
)


def installed_share(prefix):
    return Path(prefix)/'luggage_perception/share/luggage_perception'


def check(prefix):
    share = installed_share(prefix)
    missing = [name for name in REQUIRED
               if not (share/name).is_file() or (share/name).stat().st_size == 0]
    return dict(name='semantic_assets', kind='runtime_assets', passed=not missing,
                verdict='FAIL' if missing else 'PASS',
                reasons=['SEMANTIC_ASSET_MISSING_OR_EMPTY:'+name for name in missing],
                required=list(REQUIRED), share=str(share),
                scope='Nonempty installed runtime assets; not neural model qualification')


def digest(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            result.update(block)
    return result.hexdigest()


def deploy(prefix, source):
    source = Path(source).resolve(strict=True)
    share = installed_share(prefix)
    pairs = [(share/destination, source/origin) for destination, origin in LINKS]
    # Validate the whole binding before creating any link.
    for destination, origin in pairs:
        if not origin.exists():
            raise ValueError('SEMANTIC_ASSET_SOURCE_MISSING:'+str(origin))
        if destination.exists() or destination.is_symlink():
            if not destination.is_symlink() or destination.resolve() != origin.resolve():
                raise ValueError('SEMANTIC_ASSET_TARGET_CONFLICT:'+str(destination))
    for destination, origin in pairs:
        destination.parent.mkdir(parents=True, exist_ok=True)
        if not destination.is_symlink():
            destination.symlink_to(origin, target_is_directory=origin.is_dir())
    result = check(prefix)
    result['links'] = []
    for destination, origin in pairs:
        paths = sorted(origin.rglob('*')) if origin.is_dir() else [origin]
        files = {str(path.relative_to(origin)) if origin.is_dir() else origin.name:
                 dict(bytes=path.stat().st_size, sha256=digest(path))
                 for path in paths if path.is_file()
                 and not {'.git', '__pycache__'} & set(path.parts)
                 and path.suffix != '.pyc'}
        result['links'].append(dict(link=str(destination), target=str(origin), files=files))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', type=Path, required=True)
    parser.add_argument('--source-package', type=Path,
                        help='Explicit source package to link; omitted means read-only check')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('FRESH_OUTPUT_REQUIRED')
    try:
        result = (deploy(args.prefix.resolve(), args.source_package)
                  if args.source_package else check(args.prefix.resolve()))
    except (OSError, ValueError) as error:
        result = dict(passed=False, verdict='FAIL', reasons=[str(error)])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(dict(verdict=result['verdict'], reasons=result['reasons'])))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
