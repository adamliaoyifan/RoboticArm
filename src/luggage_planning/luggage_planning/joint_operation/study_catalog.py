"""Freeze a read-only catalog from the same immutable proposals used for automatic search."""
from copy import deepcopy
from dataclasses import asdict
from functools import lru_cache
from hashlib import sha256
import json
from time import monotonic_ns

from luggage_description.frame_transforms import rotate_vector
from .study_search import Target


def encode(value):
    return json.dumps(value, allow_nan=False, sort_keys=True, separators=(',', ':'),
                      default=lambda value: value.item()).encode()


def identity(wire):
    from rosidl_runtime_py.convert import message_to_ordereddict
    e = wire.evidence
    return dict(session_id=wire.session_id, version=wire.version,
                evidence_sha256=sha256(encode(message_to_ordereddict(e))).hexdigest(),
                face_id=wire.selected.face_id, mask_sha256=wire.selected.mask_sha256,
                instance_id=e.instance_id, generation=e.generation, box_sequence=e.box_sequence,
                model=e.model_sha256, scene=e.scene_sha256, calibration=e.calibration_sha256,
                epoch=e.restored_epoch, revision=e.restored_revision, map=e.restored_sha256,
                owner=e.restored_owner, config=e.config_sha256, grid=e.grid.geometry_hash,
                initial_observation=e.initial_observation_id, initial_domain=e.initial_domain_sha256)


def selection_digest(selection):
    """Match planning source identity across repeated observations of the same map."""
    if selection is None:
        return None
    # As in luggage_mapping.source.same_planning_source_identity, repeated
    # observations are not changes in map revision or native occupancy.
    source = dict(selection['source'])
    source.pop('observed_revision')
    source.pop('last_integrated_stamp_ns')
    return sha256(encode(dict(selection, source=source))).hexdigest()


def corners(pose, dimensions):
    x, y, z = (v / 2 for v in dimensions)
    points = []
    for height in (-z, z):
        for u, v in ((-x, -y), (x, -y), (x, y), (-x, y)):
            delta = rotate_vector(pose.quaternion_xyzw, (u, v, height))
            points.append(tuple(a+b for a, b in zip(pose.translation, delta)))
    return points


def freeze_catalog(folder, binding, study, world_from_container, *, capture=None):
    """Bind IDs to the original window and heading, independent of search order."""
    rows = []
    seen = set()
    selection = asdict(study.selection) if hasattr(study, 'selection') else None
    evidence = dict(binding=binding, dimensions=study.dimensions, capture=capture, selection=selection,
                    world_from_container=asdict(world_from_container),
                    padding_m=getattr(study, 'padding_m', None),
                    upright_envelope=getattr(study, 'envelope_digest', None),
                    side_envelope=getattr(study, 'depth_up_envelope_digest', None))
    prefix = sha256(encode(evidence)).digest()
    selection_sha256 = selection_digest(selection)
    for rank, proposal in enumerate(study.ranked):
        window = proposal.window
        for heading in sorted(proposal.headings_deg):
            pose = Target(rank, proposal, heading).placement().container_from_box
            target = dict(key=window.key, width=window.width, depth=window.depth,
                          depth_up=window.depth_up, pose=asdict(pose),
                          selection_sha256=selection_sha256, padding_m=evidence['padding_m'])
            placement_id = sha256(prefix + encode((target, window.pose_id, heading))).hexdigest()
            if placement_id in seen:
                raise ValueError('DUPLICATE_PLACEMENT')
            seen.add(placement_id)
            world = world_from_container.compose(pose)
            display = dict(id=placement_id, rank=len(rows)+1, heading=heading, pose_id=window.pose_id,
                           center=world.translation, corners=corners(world, study.dimensions),
                           coverage=proposal.coverage, margin_m=proposal.margin_m,
                           production_reason=proposal.production_reason)
            rows.append(dict(target, display=display))
    raw = encode(dict(evidence, rows=rows, rejections=getattr(study, 'rejections', {}),
                      created_ns=monotonic_ns()))
    (folder/'targets.json').write_bytes(raw)
    return sha256(raw).hexdigest()


def _verified_bytes(folder, catalog_id):
    raw = (folder/'targets.json').read_bytes()
    if sha256(raw).hexdigest() != catalog_id:
        raise ValueError('STUDY_CATALOG_CORRUPT')
    return raw


def read_catalog(folder, catalog_id):
    return json.loads(_verified_bytes(folder, catalog_id))


@lru_cache(maxsize=1)
def _index(raw):
    """Share one immutable byte snapshot between publication and hot reads."""
    metadata = json.loads(raw)
    rows = metadata.pop('rows')
    indexed = {row['display']['id']: row for row in rows}
    if len(indexed) != len(rows):
        raise ValueError('STUDY_CATALOG_CORRUPT')
    return metadata, indexed


def read_target(folder, catalog_id, placement_id):
    metadata, indexed = _index(_verified_bytes(folder, catalog_id))
    return deepcopy(metadata), deepcopy(indexed.get(placement_id))


def publish_catalog(folder, report):
    """The atomic summary is the ready marker for this immutable pair of files."""
    catalog, indexed = _index(_verified_bytes(folder, report['catalog_id']))
    rows = indexed.values()
    recommended = None
    if report['diagnostic'] == 'STUDY_VERIFIED':
        recommended, = (row['display']['id'] for row in rows
                         if row['key'] == report['window_key']
                         and row['display']['heading'] == report['heading']
                         and row['display']['pose_id'] == report.get(
                             'pose_id', 'DWH' if report['heading'] % 180 else 'WDH'))
    data = encode(dict(session_id=report['session_id'], version=report['version'],
                       catalog_id=report['catalog_id'], status=report['diagnostic'],
                       recommended_id=recommended, rejections=catalog['rejections'],
                       items=[row['display'] for row in rows]))
    pending = folder/'catalog.tmp'
    pending.write_bytes(data)
    pending.replace(folder/'catalog.json')
    report.update(recommended_id=recommended, catalog_sha256=sha256(data).hexdigest())
