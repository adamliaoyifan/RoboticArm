"""Resolve a server-issued placement in a newly measured study of the same face."""
from dataclasses import asdict
from decimal import Decimal
from functools import lru_cache
from hashlib import sha256
import json
from time import monotonic_ns

from luggage_description.placement_rotation import placement_rotation
from luggage_planning.placement_prior.contracts import Transform
from .contracts import _same_pose
from .study_catalog import identity, read_target, selection_digest
from .study_search import Target


def open_request(session, request_id):
    """Only an existing session can own a request. No path component comes from the wire."""
    if not session.is_dir() or session.is_symlink():
        raise ValueError('STUDY_CATALOG_EXPIRED')
    requests = session/'requests'
    if requests.is_symlink():
        raise ValueError('STUDY_EVIDENCE_FAILURE')
    requests.mkdir(exist_ok=True)
    folder = requests/sha256(request_id.encode()).hexdigest()
    try:
        folder.mkdir()
    except FileExistsError:
        raise ValueError('STUDY_REQUEST_CLOSED') from None
    return folder


class CatalogRefusal(ValueError):
    """Expected request refusal recorded in the atomic study summary."""


def check_catalog(catalog, binding, now_ns):
    if not 0 <= now_ns - catalog['created_ns'] < 300 * 10**9:
        raise CatalogRefusal('STUDY_CATALOG_EXPIRED')
    if catalog['binding'] != binding:
        raise CatalogRefusal('STUDY_CANDIDATE_STALE')


@lru_cache(maxsize=1)
def _catalog_identity(summary_bytes):
    report = json.loads(summary_bytes)
    return report.get('catalog_id'), report.get('catalog_sha256')


def lookup(session, wire):
    catalog_id, digest = _catalog_identity((session/'summary.json').read_bytes())
    if catalog_id != wire.catalog_id:
        raise CatalogRefusal('STUDY_CATALOG_EXPIRED')
    catalog, row = read_target(session, wire.catalog_id, wire.placement_id)
    check_catalog(catalog, identity(wire), monotonic_ns())
    if sha256((session/'catalog.json').read_bytes()).hexdigest() != digest:
        raise ValueError('STUDY_CATALOG_CORRUPT')
    capture = catalog['capture']
    if capture:
        # Each acquisition must be new, with the same box and grasp policy.
        current = wire.suction
        if (any(getattr(current, name) != capture[name] for name in (
                'box_id', 'generation', 'contact_model_hash', 'quality_policy_sha256'))
                or current.observation_id == capture['observation_id']
                or current.domain_sha256 == capture['domain_sha256']
                or wire.confirmed_stamp_ns <= capture['stamp_ns']):
            raise CatalogRefusal('STUDY_CANDIDATE_STALE')
    if row is None:
        raise CatalogRefusal('UNKNOWN_PLACEMENT')
    return dict(row, dimensions=catalog['dimensions'])


def claim_capture(session, binding, confirmed_ns):
    """StudyNode serializes claims. Persist consumed evidence across restarts."""
    path = session/'captures.json'
    history = json.loads(path.read_bytes()) if path.exists() else []
    if (history and confirmed_ns <= history[-1]['stamp_ns']) or any(
            binding.observation_id == old['observation_id'] or
            binding.domain_sha256 == old['domain_sha256'] for old in history):
        raise ValueError('STUDY_CANDIDATE_STALE')
    history.append(dict(observation_id=binding.observation_id,
                        domain_sha256=binding.domain_sha256, stamp_ns=binding.stamp_ns))
    pending = session/'captures.tmp'
    pending.write_text(json.dumps(history))
    pending.replace(path)


def _within_cell(a, b):
    """Compare the decimal measurements, including exact 10 mm boundary pairs."""
    delta = Decimal(str(a)) - Decimal(str(b))
    return delta.is_finite() and abs(delta) < Decimal('0.010')


def _bottom(pose, dimensions):
    x, y, z = pose.translation
    height = placement_rotation(pose.quaternion_xyzw).base_size(dimensions)[2]
    return Transform((x, y, z - height/2), pose.quaternion_xyzw)


def resolve_target(row, study):
    selection = asdict(study.selection) if hasattr(study, 'selection') else None
    if (selection_digest(selection) != row['selection_sha256'] or
            row['padding_m'] != getattr(study, 'padding_m', None)):
        raise ValueError('STUDY_CANDIDATE_STALE')
    heading = row['display']['heading']
    for rank, proposal in enumerate(study.ranked):
        window = proposal.window
        if window.key != row['key']:
            continue
        if (window.depth_up != row['depth_up'] or window.pose_id != row['display']['pose_id'] or
                heading not in proposal.headings_deg or
                (window.width, window.depth) != (row['width'], row['depth']) or
                any(not _within_cell(a, b) for a,b in zip(study.dimensions, row['dimensions'], strict=True))):
            break
        # G10 uses 10 mm cells. A new height measurement moves the box centre,
        # but the contact point and directed footprint must remain identical.
        target = Target(rank, proposal, heading)
        if _same_pose(_bottom(target.placement().container_from_box, study.dimensions),
                      _bottom(Transform(**row['pose']), row['dimensions'])):
            return target
        break
    raise ValueError('STUDY_CANDIDATE_STALE')
