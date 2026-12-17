"""Reselect each automatic winner and its first alternative through the internal service."""
import json
from time import monotonic_ns

import pytest
from luggage_msgs.srv import PrepareStudy, PrepareStudyCandidate, SelectStudyFace, ConfirmStudyFace
from luggage_planning.deploy.study_evidence import prepare_request
from test_plus import run_pair, observer_owner, prepare_stack, native_stack, pickup_detector, render

from plus_directed import DirectedCapture, audit_path


@pytest.mark.parametrize('prepare_stack', ['pickup_detector_observer'], indirect=True)
@pytest.mark.parametrize('observer_owner', [render], indirect=True)
def test_directed_pair(prepare_stack, observer_owner, pickup_detector):
    f = prepare_stack

    def interact(session, snapshot, surface, initial, fresh, directory, x, y):
        view = session.read()
        selected = session.select(SelectStudyFace.Request(
            session_id=view.session_id, version=view.version, x=x, y=y))
        assert selected.diagnostic == 'SELECTED'
        view = selected.view
        reply = session.confirm(ConfirmStudyFace.Request(
            session_id=view.session_id, version=view.version,
            confirmation_id=selected.confirmation_id, request_id=directory.name+'-confirmed'))
        assert reply.diagnostic == 'COMPLETED' and reply.result.diagnostic == 'STUDY_VERIFIED'
        folder = (f.directory/'study'/reply.result.visualization_ref).parent
        catalog = json.loads((folder/'catalog.json').read_bytes())
        winner = catalog['recommended_id']
        other = next(d['id'] for d in catalog['items'] if d['id'] != winner)
        with DirectedCapture(f, pickup_detector, directory, initial) as adapter:
            for index, placement in enumerate((winner, other)):
                request_id = directory.name+f'-select-{index}'
                confirmed = adapter.stamp
                sample = adapter.capture(request_id, confirmed, monotonic_ns())
                automatic = prepare_request(view, request_id, confirmed, sample)
                fields = {key: getattr(automatic, key) for key in PrepareStudy.Request.get_fields_and_field_types()}
                wire = PrepareStudyCandidate.Request(**fields, catalog_id=catalog['catalog_id'],
                                                     placement_id=placement)
                result = adapter.submit(wire)()
                print(request_id, result.diagnostic, flush=True)
                output = (f.directory/'study'/result.visualization_ref).parent
                summary = json.loads((output/'summary.json').read_bytes())
                target = json.loads((output/'target.json').read_bytes())
                assert target['display']['id'] == summary['placement_id'] == placement
                attempts = (output/'attempts.jsonl').read_text().splitlines()
                assert len(attempts) == 1
                attempted = json.loads(attempts[0])['target']
                assert attempted['heading'] == target['display']['heading']
                assert attempted['proposal']['window']['center'] == target['pose']['translation']
                assert summary['elapsed_ns'] <= 30*10**9
                if result.diagnostic == 'STUDY_CANDIDATE_VERIFIED':
                    assert summary['validation']['recheck_ns'] <= 2*10**9
                    assert summary['path'] == json.loads((output/'path.json').read_bytes())
                    print('verified points', audit_path(output, f.params['robot_description']), flush=True)
                else:
                    assert placement == other and summary['path'] == []
                    assert result.diagnostic == json.loads(attempts[0])['reason']
        return reply.result

    run_pair(f, pickup_detector, interact=interact)
