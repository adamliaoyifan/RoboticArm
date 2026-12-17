"""Page-authenticated, display-only operations for the reviewed face."""
import re

from aiohttp import web

REFERENCE = dict(session_id=str, version=int, catalog_id=str)
SCHEMA = {
    'catalog': dict(REFERENCE, offset=int, pose_id=str),
    'choose': dict(REFERENCE, placement_id=str, request_id=str),
    'progress': dict(REFERENCE, request_id=str),
}


def candidate_action(backend, op, body):
    """StudyPage has checked the origin, key, version and exact JSON schema."""
    if op == 'catalog' and body['offset'] < 0:
        raise web.HTTPBadRequest(text='INVALID_OFFSET')
    if op != 'catalog' and not re.fullmatch('[A-Za-z0-9_-]{1,128}', body['request_id']):
        raise web.HTTPBadRequest(text='INVALID_REQUEST')
    try:
        return backend.candidate(op, **body)
    except ValueError as error:
        reason = str(error)
        if not re.fullmatch('[A-Z_]{1,80}', reason):
            reason = 'CANDIDATE_UNAVAILABLE'
        raise web.HTTPConflict(text=reason) from error
