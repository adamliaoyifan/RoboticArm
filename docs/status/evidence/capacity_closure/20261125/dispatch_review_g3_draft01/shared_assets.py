"""Deploy explicit shared semantic links; verify link topology and exact contents."""
import argparse
import hashlib
import json
from pathlib import Path


def sha(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as source:
        for block in iter(lambda: source.read(1024 * 1024), b''):
            value.update(block)
    return value.hexdigest()


def inventory(target):
    target = Path(target)
    paths = [target] if target.is_file() else sorted(target.rglob('*'))
    return {('.' if path == target else str(path.relative_to(target))):
            dict(sha256=sha(path), bytes=path.stat().st_size)
            for path in paths if path.is_file() and '__pycache__' not in path.parts
            and path.suffix not in ('.pyc', '.pyo')}


def verify(receipt):
    for record in receipt['links']:
        link = Path(record['link'])
        if not link.is_symlink():
            raise ValueError('SHARED_LINK_MISSING:' + str(link))
        if str(link.resolve()) != record['target']:
            raise ValueError('SHARED_LINK_RETARGETED:' + str(link))
        if not link.exists():
            raise ValueError('SHARED_ASSET_MISSING:' + str(link))
        if inventory(link.resolve()) != record['files']:
            raise ValueError('SHARED_ASSET_CONTENT_DRIFT:' + str(link))


def deploy(workspace, primary, output):
    if output.exists():
        raise ValueError('ASSET_RECEIPT_ALREADY_EXISTS')
    share = workspace / 'install-production/luggage_perception/share/luggage_perception'
    source = primary / 'src/luggage_perception'
    pairs = [(share / 'vendor' / name, source / 'vendor' / name)
             for name in ('clip_pkg', 'clip_models', 'deps')]
    pairs.append((share / 'models/yolov8s-world.pt', source / 'yolov8s-world.pt'))
    # Validate the entire deployment before creating any link. Never overwrite.
    for link, target in pairs:
        if link.exists() or link.is_symlink():
            raise ValueError('INSTALL_ASSET_ALREADY_EXISTS:' + str(link))
        if not target.exists() or not inventory(target):
            raise ValueError('SOURCE_ASSET_MISSING:' + str(target))
    records = []
    for link, target in pairs:
        link.parent.mkdir(parents=True, exist_ok=True)
        link.symlink_to(target.resolve(), target_is_directory=target.is_dir())
        records.append(dict(link=str(link), target=str(target.resolve()), files=inventory(target)))
    receipt = dict(schema='shared-semantic-assets-v1', links=records,
                   authorization='User permits path links for CLIP vendor and YOLO-World weights')
    verify(receipt)
    output.write_text(json.dumps(receipt, indent=2) + '\n')
    return receipt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--receipt', type=Path, required=True)
    parser.add_argument('--deploy', action='store_true')
    parser.add_argument('--workspace', type=Path)
    parser.add_argument('--primary', type=Path)
    args = parser.parse_args()
    try:
        if args.deploy:
            if not args.workspace or not args.primary:
                raise ValueError('DEPLOY_ROOTS_REQUIRED')
            receipt = deploy(args.workspace, args.primary, args.receipt)
        else:
            receipt = json.loads(args.receipt.read_text())
            verify(receipt)
        print(json.dumps(dict(passed=True, links=len(receipt['links']),
                             files=sum(len(row['files']) for row in receipt['links']))))
        return 0
    except (OSError, ValueError, KeyError) as error:
        print(json.dumps(dict(passed=False, reason=str(error))))
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
