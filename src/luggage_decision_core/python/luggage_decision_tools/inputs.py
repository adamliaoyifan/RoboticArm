"""Source freeze checks and explicit read-only/offline fixture derivation."""
import json
import math
from pathlib import Path
from .evidence import sha256


EXPECTED_CLOSURE = '017708836627b392d0c83d4186b78da95b3a2b3af99003cadec1e776c533bd32'


def read_matrix(path):
    value = json.loads(Path(path).read_text())
    if value['schema'] != 'cpp-joint-decision-mvp-frozen-inputs-v1':
        raise ValueError('UNKNOWN_MATRIX_SCHEMA')
    if (value['closure_sha256'] != EXPECTED_CLOSURE or value['scene_ceiling_m'] != 2.01
            or value['atlas'] or value['tilt_limit_deg'] != 10.):
        raise ValueError('FROZEN_MATRIX_PROFILE_MISMATCH')
    for name, row in value['files'].items():
        raw = Path(name).read_bytes()
        if len(raw) != row['bytes'] or sha256(raw) != row['sha256']:
            raise ValueError('FROZEN_INPUT_HASH_MISMATCH:' + name)
    return value


def validate_box(box):
    if not box.get('id') or len(box['dimensions_wdh']) != 3:
        raise ValueError('INVALID_BOX_ID_OR_DIMENSIONS')
    if not all(math.isfinite(x) and x > 0 for x in box['dimensions_wdh']):
        raise ValueError('INVALID_BOX_DIMENSIONS')
    if box.get('orientation_class', 'wdh') not in ['wdh', 'dwh']:
        raise ValueError('UNSUPPORTED_OPERATION_ORIENTATION')


def matrix_receipt(matrix):
    return dict(closure_sha256=matrix['closure_sha256'], files=len(matrix['files']),
                singles=[x['id'] for x in matrix['singles']],
                sequences=[dict(id=x['id'], item_count=len(x['items'])) for x in matrix['sequences']],
                scoring_authorized=False)


def baseline_tilt_diagnostic(matrix):
    rows=[]
    for unit in matrix['singles']:
        path=Path(unit['folder'])/'audit.json'
        raw=path.read_bytes();value=json.loads(raw)
        tilt=float(value['max_carried_box_tilt_deg'])
        rows.append(dict(unit=unit['id'],source=str(path),source_sha256=sha256(raw),
                         sampled_max_carried_box_tilt_deg=tilt,
                         sampled_tilt_le_10=bool(math.isfinite(tilt) and tilt<=10.)))
    return dict(scope='inherited B0 single-scene sampled tilt diagnostic; not continuous proof or a new gate',
                units=rows,N_B0_tilt_le_10=sum(row['sampled_tilt_le_10'] for row in rows),N_B0=len(rows))
