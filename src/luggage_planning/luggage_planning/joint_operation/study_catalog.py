"""Freeze every directed placement before automatic search. Publish after recheck."""
from dataclasses import asdict
from hashlib import sha256
import json
from time import monotonic_ns

from luggage_description.frame_transforms import rotate_vector
from .study_search import Target


def encode(value):
    return json.dumps(value, allow_nan=False, sort_keys=True, separators=(',', ':'),
                      default=lambda value: value.item()).encode()


def identity(wire):
    e = wire.evidence
    return dict(session_id=wire.session_id, version=wire.version,
                face_id=wire.selected.face_id, mask_sha256=wire.selected.mask_sha256,
                instance_id=e.instance_id, generation=e.generation, box_sequence=e.box_sequence,
                model=e.model_sha256, scene=e.scene_sha256, calibration=e.calibration_sha256,
                epoch=e.restored_epoch, revision=e.restored_revision, map=e.restored_sha256,
                owner=e.restored_owner, config=e.config_sha256, grid=e.grid.geometry_hash,
                initial_observation=e.initial_observation_id, initial_domain=e.initial_domain_sha256)


def corners(pose, dimensions):
    x, y, z = (v / 2 for v in dimensions)
    points = []
    for height in (-z, z):
        for u, v in ((-x, -y), (x, -y), (x, y), (-x, y)):
            delta = rotate_vector(pose.quaternion_xyzw, (u, v, height))
            points.append(tuple(a+b for a, b in zip(pose.translation, delta)))
    return points


def freeze_catalog(folder, binding, study, world_from_container):
    """Bind IDs to the original window and heading, independent of search order."""
    rows = []
    seen = set()
    prefix = encode(binding)
    for rank, proposal in enumerate(study.ranked):
        window = proposal.window
        for heading in sorted(proposal.headings_deg):
            key = window.key
            placement_id = sha256(prefix + encode((key, heading))).hexdigest()
            if placement_id in seen:
                raise ValueError('DUPLICATE_PLACEMENT')
            seen.add(placement_id)
            pose = Target(rank, proposal, heading).placement().container_from_box
            world = world_from_container.compose(pose)
            display = dict(id=placement_id, rank=len(rows)+1, heading=heading,
                           center=world.translation, corners=corners(world, study.dimensions),
                           coverage=proposal.coverage, margin_m=proposal.margin_m,
                           production_reason=proposal.production_reason)
            rows.append(dict(key=key, width=window.width, depth=window.depth,
                             pose=asdict(pose), display=display))
    raw = encode(dict(binding=binding, dimensions=study.dimensions, rows=rows,
                      created_ns=monotonic_ns()))
    (folder/'targets.json').write_bytes(raw)
    return sha256(raw).hexdigest()


def read_catalog(folder, catalog_id):
    raw = (folder/'targets.json').read_bytes()
    if sha256(raw).hexdigest() != catalog_id:
        raise ValueError('STUDY_CATALOG_CORRUPT')
    return json.loads(raw)


def publish_catalog(folder, report):
    """The atomic summary is the ready marker for this immutable pair of files."""
    catalog = read_catalog(folder, report['catalog_id'])
    rows = catalog['rows']
    recommended = None
    if report['diagnostic'] == 'STUDY_VERIFIED':
        recommended, = (row['display']['id'] for row in rows
                         if row['key'] == report['window_key']
                         and row['display']['heading'] == report['heading'])
    data = encode(dict(session_id=report['session_id'], version=report['version'],
                       catalog_id=report['catalog_id'], status=report['diagnostic'],
                       recommended_id=recommended, items=[row['display'] for row in rows]))
    pending = folder/'catalog.tmp'
    pending.write_bytes(data)
    pending.replace(folder/'catalog.json')
    report.update(recommended_id=recommended, catalog_sha256=sha256(data).hexdigest())
