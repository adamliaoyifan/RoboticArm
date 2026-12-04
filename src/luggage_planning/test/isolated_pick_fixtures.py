"""Measured typed pickup request shared by independent-pick tests."""
from types import SimpleNamespace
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

