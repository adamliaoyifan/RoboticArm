"""Shared ROS fixtures for the offline and two-process G7 interface checks."""
from luggage_msgs import msg, srv


def messages():
    return [msg.BoxTopEstimate, msg.StudyEvidence, msg.StudyFace,
            msg.StudyResult, msg.StudySegment, msg.StudyView]


def services():
    return [srv.ConfirmStudyFace, srv.PrepareStudy, srv.PrepareStudyCandidate,
            srv.ReadStudyView, srv.SelectStudyFace]


def sample(cls):
    if cls is msg.BoxTopEstimate:
        top = cls(instance_id="箱-A", frame_seq=102, generation=5, valid=True,
                  yolo_optical_frame="d555", width=.41, depth=.28, yaw=1.5,
                  yaw_valid=True, confidence=.9)
        top.header.frame_id = "world"
        top.header.stamp.sec = 42
        top.center.z = .55
        top.normal.z = 1.
        return top
    if cls is msg.StudyFace:
        return cls(face_id="P3", mask_sha256="a" * 64)
    if cls is msg.StudyEvidence:
        evidence = cls(operator_id="复核", instance_id="箱-A", generation=5,
                       source_revision=1948, restored_owner="O", restored_epoch="epoch-9",
                       restored_revision=7, restored_sha256="b" * 64,
                       initial_stamp_ns=42_000_000_000, start_state_stamp_ns=42_100_000_000,
                       start_joints=[.1, -.2, .3, -.4, .5, -.6])
        evidence.grid.frame_id = "container_link"
        evidence.grid.resolution = .01
        evidence.grid.shape = [149, 197, 159]
        evidence.world_from_container.rotation.w = 1.
        return evidence
    if cls is msg.StudySegment:
        return cls(stage="place_retreat", waypoint_count=3, duration_s=.875)
    if cls is msg.StudyResult:
        return cls(diagnostic="只读", segments=[sample(msg.StudySegment)])
    session = dict(session_id="G7-复验", version=2**35 + 1)
    if cls is msg.StudyView:
        return cls(**session, state="selected", evidence=sample(msg.StudyEvidence),
                   selected=sample(msg.StudyFace), faces=[sample(msg.StudyFace)])
    if cls is srv.ReadStudyView.Request:
        return cls()
    if cls is srv.ReadStudyView.Response:
        return cls(view=sample(msg.StudyView))
    if cls is srv.SelectStudyFace.Request:
        return cls(**session, x=15, y=28)
    if cls is srv.SelectStudyFace.Response:
        return cls(view=sample(msg.StudyView), confirmation_id="confirm-1")
    if cls is srv.ConfirmStudyFace.Request:
        return cls(**session, confirmation_id="confirm-1", request_id="init-1")
    if cls in (srv.PrepareStudy.Request, srv.PrepareStudyCandidate.Request):
        request = cls(**session, request_id="prepare-1", evidence=sample(msg.StudyEvidence),
                      selected=sample(msg.StudyFace), confirmed_stamp_ns=42_200_000_000,
                      robot_state_stamp_ns=42_300_000_000, robot_joints=[.1, .2, .3, .4, .5, .6])
        if cls is srv.PrepareStudyCandidate.Request:
            request.catalog_id = "catalog-A"
            request.placement_id = "P3-WHD-180"
        return request
    if cls in (srv.PrepareStudy.Response, srv.PrepareStudyCandidate.Response,
               srv.ConfirmStudyFace.Response):
        return cls(result=sample(msg.StudyResult))
    raise TypeError(cls)
