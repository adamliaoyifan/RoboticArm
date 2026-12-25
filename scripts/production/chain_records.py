"""Verified readers shared by the driver, physical transitions and execution journals."""
import gzip
from hashlib import sha256
import json
from pathlib import Path

from accept_simulation import require
from luggage_newton.step_trace import iter_steps


def decode_cdr(raw, schema, error='CONTROLLER_CDR'):
    from rclpy.serialization import deserialize_message, serialize_message

    try:
        message = deserialize_message(raw, schema)
        wire = serialize_message(message)
    except (RuntimeError, ValueError, OverflowError) as exc:
        raise ValueError(error) from exc
    require(len(raw) == len(wire) and raw[:4] == wire[:4], error)
    return message


def iter_rows(path):
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            require(isinstance(row, dict), 'INVALID_TRACE:' + path.name)
            yield row


def read_payload(folder, record):
    name = record['file']
    path = folder/name
    require(not Path(name).is_absolute() and path.parent in (folder, folder/'reference')
            and not path.is_symlink()
            and not path.parent.is_symlink(), 'CAPTURE_PATH')
    raw = path.read_bytes()
    if name.endswith('.gz'):
        require(record['encoding'] == 'gzip' and len(raw) == record['stored_bytes']
                and sha256(raw).hexdigest() == record['stored_sha256'], 'STORED_CAPTURE:' + name)
        raw = gzip.decompress(raw)
    allow_empty = name.endswith(('_stdout.gz', '_stderr.gz'))
    require((bool(raw) or allow_empty) and len(raw) == record['bytes']
            and sha256(raw).hexdigest() == record['sha256'],
            'CAPTURE_DIGEST:' + name)
    if name.endswith(('.json.gz', '.json.cdr')):
        json.loads(raw)
    return raw


def driver_release_callbacks(driver, records):
    """Map each asynchronous release receipt to its original request slot."""
    from luggage_mapping.observer import release_acknowledged
    from uld_occ_observer.srv import GetSnapshot, ReleaseSnapshot

    schemas = dict(observer_get_snapshot_request=GetSnapshot.Request,
                   observer_get_snapshot_response=GetSnapshot.Response,
                   observer_release_request=ReleaseSnapshot.Request,
                   observer_release_response=ReleaseSnapshot.Response)
    callbacks = {}
    handle = release = None
    expected = GetSnapshot.Request
    previous = 0
    for i, row in enumerate(records):
        name = row['file'].partition('_')[2].removesuffix('.cdr')
        schema = schemas.get(name)
        if schema is None:
            continue
        error = f'DRIVER_RELEASE:{i}'
        stamp = row.get('wall_monotonic')
        require(schema is expected and row['file'] == f'{i:04d}_{name}.cdr'
                and row.get('ros_type') == schema.__module__ + '.' + schema.__name__
                and type(stamp) in (float, int) and previous < stamp < float('inf'), error)
        previous = stamp
        message = decode_cdr(read_payload(driver, row), schema, error)
        if schema is GetSnapshot.Request:
            expected = GetSnapshot.Response
        elif schema is GetSnapshot.Response:
            handle = message.handle
            require(bool(handle) == (message.status == 'OK'), error)
            expected = ReleaseSnapshot.Request if handle else GetSnapshot.Request
        elif schema is ReleaseSnapshot.Request:
            require(message.handle == handle, error)
            release = i
            expected = ReleaseSnapshot.Response
        else:
            require(release_acknowledged(message) and records[i-1]['wall_monotonic'] < stamp
                    and (i+1 == len(records) or stamp < records[i+1]['wall_monotonic']), error)
            callbacks[i] = release
            expected = GetSnapshot.Request
    require(expected is GetSnapshot.Request, 'DRIVER_RELEASE_INCOMPLETE')
    return callbacks


def transition_steps(folder, events):
    """Use the checked chunk index for sparse reads. _check_world still audits every step."""
    from luggage_newton import step_trace

    chunks = folder/step_trace.DIRECTORY
    if not chunks.is_dir():
        yield from iter_steps(folder)
        return
    targets = iter(seq for event in events for seq in (event['seq'], event['seq'] + 1))
    target = next(targets, None)
    for entry in step_trace._entries(chunks):
        if target is None:
            break
        if target > entry['last_seq']:
            continue
        lines = step_trace._chunk(chunks, entry).splitlines()
        while target is not None and target <= entry['last_seq']:
            require(target >= entry['first_seq'], 'PICKUP_V2_STEP_ORDER')
            yield json.loads(lines[target - entry['first_seq']])
            target = next(targets, None)
        del lines
