"""Rebuild the private load states and recheck the same six joint traces."""
from dataclasses import asdict, replace
from hashlib import sha256
import json
import math
from time import monotonic_ns

from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.snapshot import build_private_snapshot
from .contracts import OPERATION_JOINTS, _same_pose, admit_operation_plan, seal_operation_plan
from .planner import certificate_matches
from .scenes import PHASES, build_operation_scenes
from .frozen_scene import decode_scene, freeze


def check_legs(plan, model):
    stages = ('align', 'pick_contact', 'pick_lift', 'carry', 'place_release', 'place_retreat')
    if tuple(leg.name for leg in plan.legs) != stages:
        raise ValueError('STUDY_STAGE_ORDER')
    if tuple(leg.phase for leg in plan.legs) != ('pick', 'pick', 'carry', 'carry', 'carry', 'retreat'):
        raise ValueError('STUDY_LOAD_STATE')
    for leg in plan.legs:
        if leg.joint_names != OPERATION_JOINTS:
            raise ValueError('STUDY_JOINT_ORDER')
        if len(leg.knots) < 2:
            raise ValueError('STUDY_EMPTY_LEG:' + leg.name)
        for knot in leg.knots:
            for name, position in zip(OPERATION_JOINTS, knot.positions, strict=True):
                joint = model.urdf.joints[name]
                if not joint['lower'] <= position <= joint['upper']:
                    raise ValueError('STUDY_JOINT_LIMIT:' + leg.name)


def project_path(plan, model):
    """Only call after successful independent recheck. TCP is the suction contact in world."""
    check_legs(plan, model)
    path = []
    for leg in plan.legs:
        points = []
        for knot in leg.knots:
            matrix = model.urdf.tcp(knot.positions, model.path)
            point = matrix[:3, 3].tolist()
            if not all(map(math.isfinite, point)):
                raise ValueError('STUDY_INVALID_CONTACT')
            points.append(point)
        path.append(dict(name=leg.name, points=points))
    return path


def validate_binding(plan, candidate, target, snapshot, model):
    check_legs(plan, model)
    if (candidate.scenes.base_identity != snapshot.identity or
            plan.identity.snapshot_id != sha256(repr(snapshot.identity).encode()).hexdigest()):
        raise ValueError('STUDY_MAP_KEY')
    expected = snapshot.world_from_container.compose(target.placement().container_from_box)
    if not _same_pose(expected, plan.world_from_settled_box):
        raise ValueError('STUDY_DIRECTED_POSE')
    if candidate.predicted_attachment != plan.predicted_attachment:
        raise ValueError('STUDY_ATTACHMENT')
    if candidate.world_from_pick_tool != plan.world_from_pick_tool:
        raise ValueError('STUDY_TOOL_OFFSET')
    admit_operation_plan(plan, plan.identity, plan.plan_digest)
    if target.proposal.window.depth_up:
        from .place_targets import placement_waypoints
        attachment = plan.predicted_attachment
        tool_from_box = Transform(attachment.t_tool_box_translation,
                                  attachment.t_tool_box_quaternion_xyzw)
        _, release, tool, entry, retreat = placement_waypoints(
            snapshot.world_from_container, target.placement().container_from_box,
            tool_from_box.inverse(), depth_up=True,
            measured_height=target.proposal.window.rotation.base_size(attachment.measured_dimensions_wdh)[2])
        if not (_same_pose(release, plan.world_from_place_box) and _same_pose(tool, plan.world_from_place_tool)):
            raise ValueError('STUDY_RELEASE_POSE')
        if not _same_pose(entry, candidate.place_entry) or not _same_pose(retreat, candidate.place_retreat):
            raise ValueError('STUDY_APPROACH_RETREAT')


def recheck(node, provider, current, baseline, snapshot, target, plan, candidate, deadline, folder, report):
    started = monotonic_ns()
    validate_binding(plan, candidate, target, snapshot, node.model)
    arguments = dict(pickup_object_id=candidate.scenes.pickup_object_id,
                     geometry=plan.predicted_attachment, world_from_pick_box=plan.world_from_pick_box,
                     world_from_settled_box=plan.world_from_settled_box)
    phases = provider.phases(current, owner_id=provider.identity.owner_id, stage='recheck', **arguments)
    # CDR padding can vary on reconstruction. Compare every typed field,
    # then bind the native receipt to the actual rebuilt bytes below.
    report['phases'] = {}
    for name in PHASES:
        original = candidate.scenes.for_phase(name).scene_cdr
        rebuilt = phases.for_phase(name).scene_cdr
        fields = [sha256(freeze(decode_scene(raw))).hexdigest() for raw in (original, rebuilt)]
        report['phases'][name] = dict(original=fields[0], rebuilt=fields[1],
                                      same_bytes=original == rebuilt)
        if fields[0] != fields[1]:
            (folder/(name+'.original.cdr')).write_bytes(original)
            (folder/(name+'.rebuilt.cdr')).write_bytes(rebuilt)
            raise ValueError('STUDY_PHASE_MISMATCH:' + name)
    legs = folder/'legs'
    legs.mkdir()
    for leg in plan.legs:
        (legs/(leg.name+'.json')).write_text(json.dumps(asdict(leg), allow_nan=False))

    def certify(label, world, scenes):
        identity = replace(plan.identity, snapshot_id=sha256(repr(world.identity).encode()).hexdigest())
        draft = seal_operation_plan(replace(plan, identity=identity, certificate_id='pending-native-certification'))
        checked = replace(candidate, scenes=scenes)
        receipt = node.preparation.planner.certification.certify(
            draft, checked, deadline=deadline, cancelled=lambda:False)
        report[label] = dict(reason=receipt.reason, scenes=scenes.digests,
                             certificate_id=receipt.certificate_id, digest=receipt.draft_digest)
        if not certificate_matches(receipt, draft, checked):
            raise ValueError('STUDY_CERTIFICATION:' + label + ':' + receipt.reason)

    certify('compressed', snapshot, phases)
    try:
        exact = build_private_snapshot(current.surface, baseline, node.model.model_sha256, node.container,
            volume=current.volume, collision_margin_m=node.margin, vertical_collision_margin_m=node.vertical_margin)
    except ValueError as error:
        if str(error) != 'private obstacle budget exceeded' or provider.events[-1]['lost_cells'] != 0:
            raise
        report['exact'] = dict(reason='not_evaluated', detail=str(error))
    else:
        certify('exact', exact, build_operation_scenes(exact, **arguments))
    report['recheck_ns'] = monotonic_ns()-started
