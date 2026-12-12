"""Single-writer local pickup evidence index and exact, read-only retrieval."""

import hashlib
import json
from pathlib import Path
import time

from rclpy.serialization import serialize_message


def case_path(root, request_id):
    return Path(root) / hashlib.sha256(request_id.encode('utf-8')).hexdigest()


def lookup(root, request_id, *, observation_id=''):
    path = case_path(root, request_id)
    try:
        record = json.loads((path / 'manifest.json').read_bytes())
    except FileNotFoundError:
        return dict(status='pending' if path.exists() else 'not_found')
    if record['request_id'] != request_id:
        return dict(status='request_mismatch')
    if observation_id and record['observation_id'] != observation_id:
        return dict(status='observation_mismatch')
    if (path / 'revoked').exists():
        return dict(status='revoked')
    if record.get('expires_at_ns') is not None and time.time_ns() >= record['expires_at_ns']:
        return dict(status='expired')
    for row in record['records']:
        try:
            raw = (path / row['file']).read_bytes()
        except OSError:
            return dict(status='missing_cdr', topic=row['topic'])
        if hashlib.sha256(raw).hexdigest() != row['sha256']:
            return dict(status='corrupt_cdr', topic=row['topic'])
    return dict(record, directory=str(path))


def revoke(root, request_id):
    path = case_path(root, request_id)
    if not path.is_dir():
        return False
    (path / 'revoked').touch()
    return True


def _pose(pose):
    p, q = pose.position, pose.orientation
    return dict(position=dict(x=p.x, y=p.y, z=p.z),
                orientation=dict(x=q.x, y=q.y, z=q.z, w=q.w))


def _pick_summary(box):
    return dict(
        frame_id=box.header.frame_id,
        top_surface_pose=_pose(box.top_surface_pose) if box.top_surface_valid else None,
        candidates=[dict(candidate_id=c.candidate_id, rank=c.rank,
                         contact_pose=_pose(c.contact_pose)) for c in box.suction_candidates])


class PickupStore:
    """The root belongs to one capture process. A published manifest is immutable."""

    def __init__(self, root, max_disk_bytes):
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        self.remaining = max_disk_bytes - sum(p.stat().st_size for p in self.root.glob('*/*.cdr'))

    def save(self, record, frames, suction_capture):
        path = case_path(self.root, record['request_id'])
        path.mkdir(exist_ok=False)
        missing = record['missing']
        records = record['records'] = []
        for frame in frames:
            try:
                raw = serialize_message(frame.message)
                if len(raw) > self.remaining:
                    missing[frame.topic] = 'disk_limit'
                    continue
                name = '%04d.cdr' % len(records)
                (path / name).write_bytes(raw)
                self.remaining -= len(raw)
                cls = type(frame.message)
                records.append(dict(file=name, topic=frame.topic, received_ns=frame.received_ns,
                    stamp_ns=frame.stamp_ns, frame_id=frame.frame_id, bytes=len(raw),
                    sha256=hashlib.sha256(raw).hexdigest(), ros_type=cls.__module__ + '.' + cls.__name__))
                if frame.topic == 'pick':
                    record['pick'] = _pick_summary(frame.message)
            except Exception as error:
                missing[frame.topic] = 'cdr_write_failed: ' + str(error)
        if suction_capture is not None and record['success']:
            try:
                pin = suction_capture.pin(record['instance_id'], record['generation'],
                                          record['depth_stamp_ns'])
                record['suction_input'] = pin
                if pin['status'] not in ('saved', 'already_saved'):
                    missing['suction_input'] = pin['status']
            except Exception as error:
                missing['suction_input'] = str(error)
        record['status'] = 'incomplete' if missing else 'saved'
        temporary = path / 'manifest.tmp'
        temporary.write_text(json.dumps(record, allow_nan=False, indent=2) + '\n')
        temporary.replace(path / 'manifest.json')


if __name__ == '__main__':
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('request_id')
    parser.add_argument('--observation-id', default='')
    args = parser.parse_args()
    print(json.dumps(lookup(args.root, args.request_id, observation_id=args.observation_id), indent=2))
