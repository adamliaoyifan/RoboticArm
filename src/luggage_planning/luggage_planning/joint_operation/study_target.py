"""Resolve a server-issued placement in a newly measured study of the same face."""
from hashlib import sha256
import json
from time import monotonic_ns

from luggage_planning.placement_prior.contracts import Transform
from .contracts import _same_pose
from .study_catalog import identity, read_catalog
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


def lookup(session, wire):
    report = json.loads((session/'summary.json').read_bytes())
    if report.get('catalog_id') != wire.catalog_id:
        raise ValueError('STUDY_CATALOG_EXPIRED')
    catalog = read_catalog(session, wire.catalog_id)
    if not 0 <= monotonic_ns() - catalog['created_ns'] < 300 * 10**9:
        raise ValueError('STUDY_CATALOG_EXPIRED')
    if catalog['binding'] != identity(wire):
        raise ValueError('STUDY_CANDIDATE_STALE')
    if sha256((session/'catalog.json').read_bytes()).hexdigest() != report['catalog_sha256']:
        raise ValueError('STUDY_CATALOG_CORRUPT')
    for row in catalog['rows']:
        if row['display']['id'] == wire.placement_id:
            return dict(row, dimensions=catalog['dimensions'])
    raise ValueError('UNKNOWN_PLACEMENT')


def _bottom(pose, dimensions):
    x, y, z = pose.translation
    return Transform((x, y, z - dimensions[2]/2), pose.quaternion_xyzw)


def resolve_target(row, study):
    heading = row['display']['heading']
    for rank, proposal in enumerate(study.ranked):
        window = proposal.window
        if window.key != row['key']:
            continue
        if (heading not in proposal.headings_deg or
                (window.width, window.depth) != (row['width'], row['depth']) or
                any(abs(a-b) >= .010 for a,b in zip(study.dimensions, row['dimensions'], strict=True))):
            break
        # G10 uses 10 mm cells. A new height measurement moves the box centre,
        # but the contact point and directed footprint must remain identical.
        target = Target(rank, proposal, heading)
        if _same_pose(_bottom(target.placement().container_from_box, study.dimensions),
                      _bottom(Transform(**row['pose']), row['dimensions'])):
            return target
        break
    raise ValueError('STUDY_CANDIDATE_STALE')
