"""No DDS context. Exercise the two RPC budgets and display-only response checks."""
import json
from types import SimpleNamespace

import pytest
from luggage_msgs.srv import PrepareStudy, PrepareStudyCandidate

from packing_review.study_dashboard import digest, load_path
from packing_review.study_operator import summary_timeout


def test_only_initial_study_waits_for_manual_catalog():
    assert summary_timeout(30, PrepareStudy.Request()) == 43
    assert summary_timeout(30, PrepareStudyCandidate.Request()) == 33


@pytest.mark.parametrize('pose,heading', [('WDH', 0), ('WHD', 180), (None, None)])
def test_stale_orientation_refused_before_reading_path(tmp_path, pose, heading):
    data = dict(session_id='s', version=3, request_id='r', catalog_id='c', placement_id='p',
                diagnostic='STUDY_CANDIDATE_VERIFIED', pose_id='WHD', heading=0)
    ref = f"{digest('s')}/requests/{digest('r')}/summary.json"
    path = tmp_path/ref
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps(dict(data, pose_id=pose, heading=heading)))
    with pytest.raises(ValueError, match='STALE_CANDIDATE'):
        load_path(tmp_path, data, SimpleNamespace(visualization_ref=ref))
