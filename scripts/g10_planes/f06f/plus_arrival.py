"""J+ client. Only the test driver chooses a measured cell. No placement target."""
from copy import deepcopy
import json
from pathlib import Path
import shutil
from time import monotonic
import traceback

import numpy as np
from rclpy.serialization import serialize_message
from rclpy.time import Time

from luggage_mapping.placement_surface import derive_placement_surface
from luggage_msgs.msg import StudyEvidence
from luggage_msgs.srv import ConfirmStudyFace, SelectStudyFace
from luggage_perception.frozen_suction_service import binding_to_message
from luggage_perception.ros_suction_domain import domain_to_message
from luggage_planning.deploy.study_evidence import ObservedBox, Recapture
from luggage_planning.deploy.study_session import StudySession
from luggage_planning.placement_prior.snapshot import proposal_scene_hash


def measured_click(surface, index):
    planes = [p for p in surface.planes if p.mean_z_container_m >
              surface.floor_z_container_m + surface.resolution_m / 2]
    planes.sort(key=lambda p: (np.nonzero(p.mask)[0].mean(), p.plane_id))
    if len(planes) < 2 or index not in (1, 2):
        raise ValueError('TWO_MEASURED_PLANES_REQUIRED')
    plane = planes[0 if index == 1 else -1]
    y, x = np.nonzero(plane.mask)
    closest = np.argmin((y-y.mean())**2 + (x-x.mean())**2)
    return int(x[closest]), int(y[closest])


def observed(f, snapshot, surface, index, initial):
    source = snapshot.source
    volume = snapshot.volume
    e = StudyEvidence(
        operator_id='J-plus', box_sequence=index, target_label=('P3','P1')[index-1],
        instance_id=initial.domain.instance_id, generation=initial.domain.generation,
        source_sha256=source.content_sha256, source_revision=source.map_revision,
        restored_owner=source.producer, restored_epoch=source.epoch,
        restored_revision=source.map_revision, restored_sha256=source.content_sha256,
        live_stream='/luggage/perception/detection_frame',
        scene_sha256=proposal_scene_hash(f.state.scene), calibration_sha256=f.root.model.model_sha256,
        model_sha256=f.root.model.model_sha256, config_sha256=source.config_digest,
        initial_observation_id=initial.suction.observation_id,
        initial_domain_sha256=initial.domain.domain_sha256,
        initial_stamp_ns=Time.from_msg(initial.detection.header.stamp).nanoseconds,
        start_state_stamp_ns=initial.robot_state_stamp_ns, start_joints=list(initial.robot_joints))
    g = e.grid
    g.frame_id, g.geometry_hash = 'container_link', source.geometry_hash
    g.shape, g.resolution = list(volume.dimensions_xyz), volume.resolution_m
    g.origin.x, g.origin.y, g.origin.z = volume.origin_container
    t = e.world_from_container
    t.translation.x, t.translation.y, t.translation.z = f.root.container.translation
    t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w = f.root.container.quaternion_xyzw
    return ObservedBox(e, {str(p.plane_id):p.mask.tobytes() for p in surface.planes})


def arrival(f, pickup_detector, snapshot, index, directory, submit, *, interact=None):
    directory = Path(directory)
    directory.mkdir(exist_ok=True, parents=True)
    stamp = int(f.observer.stamp * 10**9)
    instance, generation = f'plus-{index}', 10+index
    surface = derive_placement_surface(snapshot, expected_source=snapshot.source)
    x, y = measured_click(surface, index)

    def sample(ns, request_id, phase):
        joints = deepcopy(f.messages[-1])
        joints.header.stamp = Time(nanoseconds=ns).to_msg()
        f.publishers[-1].publish(joints)
        frame, domain = pickup_detector.observe(f.pickup_tcp, joints.header.stamp, instance, generation)
        src = f.directory.parent/'pickup'/str(generation)
        target = shutil.copytree(src, directory/phase)
        (target/'joints.cdr').write_bytes(serialize_message(joints))
        assert frame.instance_id == instance and frame.generation == generation
        assert frame.box.suction_candidates and domain.stamp_ns == ns
        retained = f.root.observed_contacts.retain(
            domain, frame.box, request_id=request_id, observation_id=f'{instance}-{phase}',
            deadline=monotonic()+5., cancelled=lambda:False)
        if not retained.retained:
            raise ValueError(retained.reason)
        binding = binding_to_message(retained.observation.binding)
        (target/'binding.cdr').write_bytes(serialize_message(binding))
        return Recapture(frame.box, domain_to_message(domain), binding, ns, tuple(joints.position))

    initial = sample(stamp-500_000_000, f'{instance}-initial', 'initial')
    box = observed(f, snapshot, surface, index, initial)
    fresh = []

    def recapture(request_id, confirmed, entered):
        try:
            assert confirmed == stamp-50_000_000
            fresh.append(sample(stamp, request_id, 'fresh'))
            return fresh[-1]
        except Exception:
            (directory/'recapture-error.log').write_text(traceback.format_exc())
            raise

    def dispatch(request):
        assert len(fresh) == 1 and request.detection == fresh[0].detection
        if interact and hasattr(interact, "validate_fresh"):
            interact.validate_fresh(fresh[0])
        (directory/'internal.cdr').write_bytes(serialize_message(request))
        return submit(request)

    session = StudySession(lambda:box, recapture, dispatch, lambda:stamp-50_000_000,
                           timeout_ns=120*10**9)
    view = session.begin()
    (directory/'initial.cdr').write_bytes(serialize_message(view))
    (directory/'click.json').write_text(json.dumps(dict(x=x, y=y, index=index)))
    if interact:
        return interact(session, snapshot, surface, initial, fresh, directory, x, y)
    selected = session.select(SelectStudyFace.Request(
        session_id=view.session_id, version=view.version, x=x, y=y))
    assert selected.diagnostic == 'SELECTED', selected.diagnostic
    reply = session.confirm(ConfirmStudyFace.Request(
        session_id=view.session_id, version=selected.view.version,
        confirmation_id=selected.confirmation_id, request_id=f'{instance}-confirmed'))
    (directory/'reply.cdr').write_bytes(serialize_message(reply))
    assert reply.diagnostic == 'COMPLETED', reply.diagnostic
    return reply.result
