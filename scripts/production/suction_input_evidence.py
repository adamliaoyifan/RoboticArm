"""Optional exact consumed-input evidence for simulation; no sensing effects.

SuctionInputCapture owns staging/pinning in the detector. This module only binds
its existing diagnostic environment switch and audits already-written inputs.
It never reconstructs a missing transform or authorizes a grasp or trajectory.
"""
import gzip
import hashlib
import importlib
import json
import re
from pathlib import Path


def configure_capture(environment, folder, *, enabled):
    """Change only the diagnostic root when explicitly requested by the caller."""
    if not enabled:
        return dict(managed=False, enabled=bool(environment.get('ELFIN_SUCTION_INPUT_CAPTURE')))
    directory = Path(folder).resolve() / 'suction_inputs'
    environment['ELFIN_SUCTION_INPUT_CAPTURE'] = str(directory)
    return dict(managed=True, enabled=True, directory=str(directory),
                scope='exact selected detector inputs; no extra observation or motion')


def _hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _read_message(directory, row):
    from rclpy.serialization import deserialize_message
    raw = (directory / row['file']).read_bytes()
    if row['file'].endswith('.gz'):
        raw = gzip.decompress(raw)
    if hashlib.sha256(raw).hexdigest() != row['sha256']:
        raise ValueError('SELECTED_CDR_HASH_MISMATCH:' + row.get('topic', row['file']))
    module, name = row['ros_type'].rsplit('.', 1)
    return deserialize_message(raw, getattr(importlib.import_module(module), name))


def _selected_message(directory, manifest, topic):
    rows = [row for row in manifest['records'] if row['topic'] == topic
            and row['acquisition_stamp_ns'] == manifest['acquisition_stamp_ns']]
    if len(rows) != 1:
        raise ValueError('SELECTED_INPUT_NOT_UNIQUE:' + topic)
    return _read_message(directory, rows[0])


def _expected_selections(folder, invalid):
    """The driver's selected-domain receipts own the selection inventory."""
    path = folder / 'driver/manifest.json'
    expected = {}
    if not path.exists():
        if any((folder / 'driver').glob('pickup_acquisition_*/manifest.json')):
            invalid.append(dict(file='driver/manifest.json', reason='SELECTION_INVENTORY_MISSING'))
        return expected
    try:
        for row in json.loads(path.read_text())['records']:
            if not re.fullmatch(r'\d+_top_domain\.cdr', row['file']):
                continue
            domain = _read_message(path.parent, row)
            if not domain.valid:
                continue
            stamp = int(domain.header.stamp.sec)*10**9 + int(domain.header.stamp.nanosec)
            key = (domain.instance_id, int(domain.generation), stamp)
            expected.setdefault(key, dict(instance_id=key[0], generation=key[1],
                                          stamp_ns=stamp, complete=False))
    except Exception as error:
        invalid.append(dict(file='driver/manifest.json', reason=type(error).__name__+':'+str(error)))
    return expected


def _check_consumed_inputs(directory, manifest, frame, identity, captured):
    import numpy as np
    from luggage_perception.ros_message_adapters import depth_array_from_msg

    matches = [(path, record) for path, record in captured
               if tuple(record.get('identity', ())) == identity[:2]
               and record.get('stamp_ns') == identity[2]]
    if len(matches) != 1:
        raise ValueError('EXACT_CONSUMED_INPUT_NOT_UNIQUE')
    path, record = matches[0]
    if record['schema'] != 'suction-input-capture/1' or record['frame'] != frame.header.frame_id:
        raise ValueError('CONSUMED_INPUT_METADATA_MISMATCH')
    depth_msg = _selected_message(directory, manifest, '/luggage/preprocessed/camera/depth/image')
    if int(depth_msg.header.stamp.sec)*10**9+int(depth_msg.header.stamp.nanosec) != identity[2]:
        raise ValueError('SELECTED_DEPTH_STAMP_MISMATCH')
    depth = depth_array_from_msg(depth_msg)
    arrays_path = path.with_name('inputs.npz')
    with np.load(arrays_path, allow_pickle=False) as arrays:
        same_depth = depth is not None and np.array_equal(arrays['depth_mm'], depth)
        matrix = arrays['optical_to_world']
        if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
            raise ValueError('CAPTURED_TRANSFORM_INVALID')
        if depth is None or arrays['plane_labels'].shape != depth.shape or 'instance_region' not in arrays:
            raise ValueError('CAPTURED_EVALUATOR_INPUT_MISSING')
    if not same_depth:
        raise ValueError('SELECTED_DEPTH_DIFFERS_FROM_CONSUMED_INPUT')
    return dict(complete=True, depth_equal=True, case=path.parent,
                record_sha256=_hash(path), inputs_sha256=_hash(arrays_path),
                inputs_bytes=arrays_path.stat().st_size)


def audit_selected_inputs(folder):
    """Audit each receipt identity once; acquisition failures are not new cases.

    Missing/corrupt/orphan acquisition files remain errors, independently of
    whether they can be joined to a receipt. No selection is NOT_EVALUATED.
    """
    folder = Path(folder)
    captured, invalid = [], []
    for path in sorted((folder / 'suction_inputs').glob('case-*/record.json')):
        try:
            captured.append((path, json.loads(path.read_text())))
        except (OSError, ValueError) as error:
            invalid.append(dict(file=str(path.relative_to(folder)), reason=str(error)))
    selected = _expected_selections(folder, invalid)
    acquisitions = {}
    for path in sorted((folder / 'driver').glob('pickup_acquisition_*/manifest.json')):
        try:
            manifest = json.loads(path.read_text())
            frame = _selected_message(path.parent, manifest, '/luggage/perception/detection_frame')
            stamp = manifest['acquisition_stamp_ns']
            if int(frame.header.stamp.sec)*10**9+int(frame.header.stamp.nanosec) != stamp:
                raise ValueError('SELECTED_FRAME_STAMP_MISMATCH')
            key = (frame.instance_id, int(frame.generation), stamp)
            if key not in selected:
                raise ValueError('UNSELECTED_ACQUISITION_IDENTITY')
            acquisitions.setdefault(key, []).append((path.parent, manifest, frame))
        except Exception as error:
            invalid.append(dict(file=str(path.relative_to(folder)),
                                reason=type(error).__name__+':'+str(error)))
    for key, result in selected.items():
        windows = acquisitions.get(key, [])
        try:
            if not windows:
                raise ValueError('SELECTED_RAW_ACQUISITION_MISSING')
            if len(windows) != 1:
                raise ValueError('SELECTED_ACQUISITION_NOT_UNIQUE')
            directory, manifest, frame = windows[0]
            result['acquisition'] = str(directory.relative_to(folder))
            if manifest['selected_acquisition_complete'] is not True:
                raise ValueError('SELECTED_ACQUISITION_INCOMPLETE')
            result.update(_check_consumed_inputs(directory, manifest, frame, key, captured))
            result['case'] = str(result['case'].relative_to(folder))
        except Exception as error:
            # Evidence errors must not escape the owner's teardown finally.
            result['reason'] = str(error) if isinstance(error, ValueError) else type(error).__name__+':'+str(error)
    rows = list(selected.values())
    complete = not invalid and all(row['complete'] for row in rows)
    status = 'INCOMPLETE' if not complete else ('COMPLETE' if rows else 'NOT_EVALUATED')
    return dict(status=status, complete=complete, selected_count=len(rows),
                captured_count=len(captured), selected=rows, invalid=invalid,
                scope='selected input identity and depth parity; not domain replay or motion qualification')


def main(argv=None):
    """Offline audit entry: emit a new result without rewriting run evidence."""
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args(argv)
    if not args.folder.is_dir():
        parser.error('run folder does not exist')
    result = audit_selected_inputs(args.folder)
    encoded = json.dumps(result, indent=2)+'\n'
    if args.output:
        try:
            with args.output.open('x') as stream:
                stream.write(encoded)
        except FileExistsError:
            parser.error('output already exists; preserve historical results')
    print(encoded, end='')
    return 0 if result['complete'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
