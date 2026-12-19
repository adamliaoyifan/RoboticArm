"""Server-owned inputs to a read-only study. No ROS graph operations."""
from copy import deepcopy
from dataclasses import dataclass
from hashlib import sha256
from math import hypot, isclose, isfinite
from re import fullmatch
from typing import Mapping

from luggage_msgs.msg import (DetectedLuggage, FrozenSuctionObservationV2, StudyEvidence,
                              StudyFace, SuctionTopDomainV2)
from luggage_msgs.srv import PrepareStudy
from luggage_perception.frozen_suction_service import binding_from_message
from luggage_perception.ros_suction_domain import domain_from_message, require_matching_detection


@dataclass(frozen=True)
class ObservedBox:
    evidence: StudyEvidence
    measured: Mapping[str, bytes]  # one immutable row-major [y,x] bitmap per face


@dataclass(frozen=True)
class Recapture:
    detection: DetectedLuggage
    domain: SuctionTopDomainV2
    suction: FrozenSuctionObservationV2
    robot_state_stamp_ns: int
    robot_joints: tuple[float, ...]


def freeze(box: ObservedBox):
    e = deepcopy(box.evidence)
    grid = e.grid
    transform = e.world_from_container
    for field, kind in e.get_fields_and_field_types().items():
        if kind == 'string' and not getattr(e, field).strip():
            raise ValueError('MISSING_' + field)
        if field.endswith('_sha256') and not fullmatch('[a-f0-9]{64}', getattr(e, field)):
            raise ValueError('INVALID_' + field)
    # A restored observer epoch is a positive uint64. Grid epochs are
    # canonical UUIDs, including 32-digit UUIDs with leading zeroes.
    epoch = e.restored_epoch
    if not (fullmatch('[a-f0-9]{32}', epoch)
            or (fullmatch('[1-9][0-9]{0,19}', epoch) and int(epoch) < 2**64)):
        raise ValueError('INVALID_EPOCH')
    if (not e.generation or not e.box_sequence or not grid.frame_id.strip()
            or not fullmatch('[a-f0-9]{64}', grid.geometry_hash)
            or not e.source_revision or not e.restored_revision
            or min(grid.shape) < 1 or not grid.resolution > 0
            or min(e.initial_stamp_ns, e.start_state_stamp_ns) <= 0):
        raise ValueError('INVALID_IDENTITY')
    rotation = transform.rotation
    quaternion = rotation.x, rotation.y, rotation.z, rotation.w
    if not all(isfinite(n) for n in (
            *e.start_joints, grid.resolution, grid.origin.x, grid.origin.y, grid.origin.z,
            transform.translation.x, transform.translation.y, transform.translation.z,
            *quaternion)) or not isclose(hypot(*quaternion), 1., abs_tol=1e-6):
        raise ValueError('INVALID_GEOMETRY')
    masks = dict(box.measured)
    size = int(grid.shape[0]) * int(grid.shape[1])
    if not masks or any(not name.strip() or type(mask) is not bytes or len(mask) != size
                        or mask.count(0) + mask.count(1) != size or 1 not in mask
                        for name, mask in masks.items()):
        raise ValueError('INVALID_MEASURED_MASK')
    faces = [StudyFace(face_id=name, mask_sha256=sha256(mask).hexdigest())
             for name, mask in masks.items()]
    return ObservedBox(e, masks), faces


def prepare_request(view, request_id: str, confirmed_ns: int, fresh: Recapture, *,
                    catalog_id=None, placement_id=None):
    """Only the acquisition adapter supplies geometry. Bind all three records."""
    e = view.evidence
    stamp = fresh.detection.header.stamp
    acquired = stamp.sec * 10**9 + stamp.nanosec
    latest_initial = max(e.initial_stamp_ns, e.start_state_stamp_ns)
    if min(acquired, fresh.robot_state_stamp_ns) <= max(latest_initial, confirmed_ns):
        raise ValueError('STALE_CAPTURE')
    if (len(fresh.robot_joints) != 6 or not all(map(isfinite, fresh.robot_joints))):
        raise ValueError('INVALID_JOINTS')
    if (fresh.suction.observation_id == e.initial_observation_id
            or fresh.domain.domain_sha256 == e.initial_domain_sha256):
        raise ValueError('REUSED_OBSERVATION')
    domain = domain_from_message(fresh.domain)
    binding = binding_from_message(fresh.suction)
    require_matching_detection(domain, fresh.detection, generation=e.generation,
                               contact_model_hash=binding.contact_model_hash)
    if (domain.instance_id != e.instance_id or not binding.retention_id.strip()
            or not binding.observation_id.strip()
            or any(not fullmatch('[a-f0-9]{64}', digest) for digest in (
                binding.contact_model_hash, binding.samples_sha256, binding.quality_policy_sha256))
            or (binding.box_id, binding.generation, binding.domain_sha256,
                binding.request_id, binding.stamp_ns) != (
                domain.box_id, e.generation, fresh.domain.domain_sha256, request_id, acquired)):
        raise ValueError('CAPTURE_MISMATCH')
    fields = dict(
        request_id=request_id, session_id=view.session_id, version=view.version,
        evidence=deepcopy(e), selected=deepcopy(view.selected), confirmed_stamp_ns=confirmed_ns,
        detection=fresh.detection, domain=fresh.domain, suction=fresh.suction,
        robot_state_stamp_ns=fresh.robot_state_stamp_ns, robot_joints=list(fresh.robot_joints))

    if catalog_id is None and placement_id is None:
        return PrepareStudy.Request(**fields)
    from luggage_msgs.srv import PrepareStudyCandidate
    return PrepareStudyCandidate.Request(**fields, catalog_id=catalog_id, placement_id=placement_id)
