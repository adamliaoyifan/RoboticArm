"""Selected contact survives the real typed client/service/waypoint encoder."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest
from luggage_msgs.msg import DetectedLuggage, SuctionCandidate
from luggage_planning.deploy.typed_driver_adapter import TypedDriverAdapter


def request():
    box = DetectedLuggage()
    box.id = 'box'; box.header.frame_id = 'world'; box.header.stamp.sec = 1
    box.pose.position.x = .5; box.pose.position.y = .1; box.pose.position.z = .4
    box.pose.orientation.w = 1.
    box.width = .5; box.depth = .4; box.height = .32
    box.height_valid = True; box.height_source = 1; box.top_surface_valid = True
    box.top_surface_pose.position.z = .56; box.yaw_valid = True
    candidate = SuctionCandidate()
    candidate.header = box.header; candidate.instance_id = 'box'; candidate.generation = 1
    candidate.candidate_id = 'offset'; candidate.rank = 1
    candidate.model_hash = 'contact-model'; candidate.model_version = 1
    candidate.contact_pose.position.x = .532
    candidate.contact_pose.position.y = .1
    candidate.contact_pose.position.z = .56
    candidate.contact_pose.orientation.w = 1.
    box.suction_candidates = [candidate]
    fake = SimpleNamespace(_build=None, _call=lambda client, value, timeout: value)
    return TypedDriverAdapter.build_pick(fake, request_id='pick', scene_revision='scene',
        pick_message=box,suction_candidate_id='offset')


def test_contact_reaches_actual_encoder_and_certification():
    # The live Build owner is phased and O-backed; exercise that adapter rather
    # than the retired G-only node encoder. The native planner is separately tested.
    from test_isolated_pick_phases import test_service_pick_keeps_selected_contact_and_omits_unloaded_departure
    test_service_pick_keeps_selected_contact_and_omits_unloaded_departure()


@pytest.mark.parametrize('candidate_id', ['', 'missing'])
def test_missing_selection_never_falls_back_to_center(candidate_id):
    # The live Build owner's adapter must refuse before its first service call;
    # the legacy node encoder that used to guard this was retired.
    box = request().pick
    def forbidden(*args, **kwargs):
        pytest.fail('invalid candidate reached encoder')
    fake = SimpleNamespace(_build=None, _call=forbidden)
    with pytest.raises(ValueError, match='EXPLICIT_SUCTION_CANDIDATE_REQUIRED'):
        TypedDriverAdapter.build_pick(fake, request_id='pick', scene_revision='scene',
            pick_message=box, suction_candidate_id=candidate_id)
