"""Replay the original ninth window at the manual admission boundary."""
import json

from luggage_planning.joint_operation.study_catalog import read_catalog
from luggage_planning.joint_operation.study_search import DirectedStudy
from luggage_planning.joint_operation.study_target import resolve_target


def ninth_window(folder, study, view):
    catalog = read_catalog(folder, view['catalog_id'])
    choice = view['items'][16]
    row, = (r for r in catalog['rows'] if r['display']['id'] == choice['id'])
    row.update(dimensions=catalog['dimensions'])
    (folder/'target.json').write_text(json.dumps(row))
    target = resolve_target(row, study)
    assert target.rank == 8 and target.proposal not in study.shortlist
    admission = DirectedStudy(study, target, None, None, manual=True)
    assert admission.pose.translation == study.ranked[8].window.center
    assert admission.target.heading == study.ranked[8].headings_deg[0]
    (folder/'validation.json').write_text(json.dumps(dict(
        directed_target='admitted', solve='not_evaluated', reason='NO_FRESH_RETAINED_SUCTION_OBSERVATION')))
