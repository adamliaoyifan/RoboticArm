"""Isolated selected-plane solver. Both services return viewing references."""
from dataclasses import asdict
from functools import partial
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic, monotonic_ns
import traceback

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from luggage_description.placement_rotation import PlacementRotation
from luggage_msgs.msg import StudyView, StudyResult, StudySegment
from luggage_msgs.srv import PrepareStudy, PrepareStudyCandidate, PrepareJointOperationV2
from luggage_perception.frozen_suction_service import binding_from_message
from luggage_planning.deploy.study_evidence import ObservedBox, Recapture, freeze, prepare_request
from luggage_planning.pick.pickup_collision import pickup_collision_aabb
from luggage_planning.place.waypoint_generator import PLACE_RELEASE_GAP_M
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.plane_study import Selection, append_depth_up, study_plane
from luggage_planning.placement_prior.requests import _placement_surface
from luggage_planning.placement_prior.snapshot import proposal_scene_hash
from .actual_contact import RetainedContactObservation
from .collection_diagnostics import diagnostic_roots
from .contracts import _same_pose
from .placement_admission import BoundPlacementAdmission
from .preparation import PreparationInputs
from .prepare_node import PlanningInputsNode
from .study_catalog import corners, freeze_catalog, identity, publish_catalog
from .study_scene import StudySceneProvider
from .study_search import DirectedStudy, compare, manual_failure
from .study_target import CatalogRefusal, claim_capture, lookup, open_request, resolve_target
from .study_validation import project_path, recheck


def dump(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False, default=lambda v:v.item()))


def resolve_request(wire, budget):
    e = wire.evidence
    if not wire.session_id or wire.version < 2 or not wire.request_id.strip():
        raise ValueError('STUDY_SESSION_REQUIRED')
    if wire.confirmed_stamp_ns < max(e.initial_stamp_ns, e.start_state_stamp_ns):
        raise ValueError('STALE_CONFIRMATION')
    view = StudyView(session_id=wire.session_id, version=wire.version, selected=wire.selected, evidence=e)
    fresh = Recapture(wire.detection, wire.domain, wire.suction, wire.robot_state_stamp_ns,
                      tuple(wire.robot_joints))
    prepare_request(view, wire.request_id, wire.confirmed_stamp_ns, fresh)
    pickup_collision_aabb(wire.detection)
    return PrepareJointOperationV2.Request(request_id=wire.request_id, detection=wire.detection,
        observation_id=wire.suction.observation_id, generation=e.generation,
        geometry_hash=e.grid.geometry_hash, expected_map_epoch=e.restored_epoch,
        expected_map_revision=e.restored_revision, expected_model_sha256=e.model_sha256,
        robot_state_stamp_valid=True, robot_state_stamp_ns=wire.robot_state_stamp_ns,
        start_joints=list(wire.robot_joints), candidate_limit=1, budget_s=budget)


def bind_map(wire, current, container):
    e, source, volume = wire.evidence, current.source, current.volume
    face = wire.selected
    grid, t = e.grid, e.world_from_container
    pose = Transform((t.translation.x, t.translation.y, t.translation.z),
                     (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
    if ((e.restored_owner, e.restored_epoch, e.restored_revision, e.restored_sha256, e.config_sha256)
            != (source.producer, source.epoch, source.map_revision, source.content_sha256, source.config_digest)
            or (grid.frame_id, grid.geometry_hash, tuple(grid.shape), grid.resolution)
            != ('container_link', source.geometry_hash, volume.dimensions_xyz, volume.resolution_m)
            or (grid.origin.x, grid.origin.y, grid.origin.z) != volume.origin_container
            or not _same_pose(pose, container)):
        raise ValueError('STUDY_MAP_KEY')
    if not face.face_id.isdecimal() or str(int(face.face_id)) != face.face_id:
        raise ValueError('STUDY_FACE_REQUIRED')
    from luggage_mapping.placement_surface import derive_placement_surface
    surface = derive_placement_surface(current, expected_source=source)
    _, faces = freeze(ObservedBox(e, {str(p.plane_id):p.mask.tobytes() for p in surface.planes}))
    if face not in faces:
        raise ValueError('SELECTED_PLANE_CHANGED')
    return Selection(source, int(face.face_id), face.mask_sha256)


class StudyNode(PlanningInputsNode):
    def __init__(self, **kwargs):
        if any(diagnostic_roots()):
            raise ValueError('ISOLATED_STUDY_EVIDENCE_REQUIRED')
        super().__init__('plane_study', allow_path_cache=False, **kwargs)
        if not self._evidence or self.map_backend != 'observer' or self.cpp_decision is not None:
            raise ValueError('ISOLATED_STUDY_OBSERVER_REQUIRED')
        self.create_service(PrepareStudy, '/g10/study/prepare', self.prepare_study,
                            callback_group=ReentrantCallbackGroup())
        self.create_service(PrepareStudyCandidate, '/g10/study/prepare_candidate', self.prepare_study,
                            callback_group=ReentrantCallbackGroup())

    def prepare_study(self, wire, response):
        if not self._active.acquire(blocking=False):
            response.result.diagnostic = 'BUSY'
            return response
        started = monotonic_ns()
        budget = min(30., self.budget.max_budget_s)
        deadline = monotonic() + budget
        session = Path(self._evidence)/sha256(wire.session_id.encode()).hexdigest()
        manual = isinstance(wire, PrepareStudyCandidate.Request)
        report = dict(session_id=wire.session_id, version=wire.version, request_id=wire.request_id,
                      face_id=wire.selected.face_id, mask_sha256=wire.selected.mask_sha256)
        try:
            if manual:
                try:
                    folder = open_request(session, wire.request_id)
                except ValueError as error:
                    response.result.diagnostic = str(error)
                    return response
                report.update(catalog_id=wire.catalog_id, placement_id=wire.placement_id, path=[])
            else:
                folder = session
                if folder.exists():
                    response.result.diagnostic = 'STUDY_SESSION_CLOSED'
                    return response
                folder.mkdir()
            self._begin_request_evidence()
            try:
                row = lookup(session, wire) if manual else None
                self._record('study_candidate_request' if manual else 'study_request', wire)
                request = resolve_request(wire, budget)
                self.connection_sessions.begin(request.request_id, deadline)
                try:
                    result = self.solve(wire, request, folder, report, deadline, row)
                finally:
                    self.connection_sessions.finish()
            except Exception as error:
                if isinstance(error, CatalogRefusal):
                    report.update(refusal_stage='catalog_lookup', refusal_reason=str(error))
                else:
                    (folder/'refusal.log').write_text(traceback.format_exc())
                reason = 'SEARCH_INCOMPLETE' if monotonic() >= deadline else str(error)
                result = StudyResult(diagnostic=reason or type(error).__name__)
            report.update(diagnostic=result.diagnostic,
                          solver_ns=monotonic_ns() - started)
            if not manual and 'catalog_id' in report:
                publishing = monotonic_ns()
                publish_catalog(folder, report)
                report['recommendation_publish_ns'] = monotonic_ns() - publishing
            report['elapsed_ns'] = monotonic_ns() - started
            pending = folder/'summary.tmp'
            dump(pending, report)
            pending.replace(folder/'summary.json')
            result.visualization_ref = str((folder/'summary.json').relative_to(self._evidence))
            response.result = result
        except Exception as error:
            self.get_logger().error(str(error))
            response.result = StudyResult(diagnostic='STUDY_EVIDENCE_FAILURE')
        finally:
            self._active.release()
        return response

    def solve(self, wire, request, folder, report, deadline, row=None):
        e = wire.evidence
        if (e.model_sha256 != self.model.model_sha256 or
                any(abs(a-b) > self.start_tolerance for a,b in zip(e.start_joints, request.start_joints))):
            raise ValueError('STUDY_START_MISMATCH')
        domain = self._current(request)
        if domain.digest() != wire.domain.domain_sha256:
            raise ValueError('STUDY_DOMAIN_MISMATCH')
        observation = RetainedContactObservation(binding_from_message(wire.suction), domain)

        def retain(limit):
            result = self.observed_contacts.retain(domain, request.detection,
                request_id=request.request_id, observation_id=request.observation_id,
                expected_observation=observation, deadline=limit, cancelled=lambda:False)
            if not result.retained:
                raise ValueError(result.reason)
            self._current(request, frozen_domain=domain)

        retain(deadline)
        if row is not None:
            claim_capture(folder.parent.parent, observation.binding, wire.confirmed_stamp_ns)
        current = self.map_port.capture(scene_revision=self.revision, request_id=request.request_id,
            expected_epoch=e.restored_epoch, expected_revision=e.restored_revision,
            deadline=deadline, require_latest=False)
        selection = bind_map(wire, current, self.container)
        depth_up = row is not None and row['depth_up']
        provider = StudySceneProvider(current, owner_id=e.restored_owner,
            envelope_height_m=PlacementRotation(0., depth_up).base_size(domain.box_wdh)[2],
            owned_pickup_id=self.pickup_id, depth_up=depth_up)
        report.update(scenes=provider.events, dimensions=domain.box_wdh,
                      source=asdict(current.source), observation=observation.binding.digest())

        def build(scene, stage):
            if proposal_scene_hash(scene) != e.scene_sha256:
                raise ValueError('STUDY_SCENE_CHANGED')
            return provider.build(current, scene, self.model.model_sha256, self.container,
                owner_id=e.restored_owner, collision_margin_m=self.margin,
                vertical_collision_margin_m=self.vertical_margin, stage=stage)

        baseline = self._scene(deadline)
        snapshot = build(baseline, 'initial')

        def refresh(_, limit):
            retain(limit)
            refreshed = build(self._scene(limit), 'refresh')
            if (refreshed.identity != snapshot.identity or
                    not self.map_port.current(current.source, deadline=limit)):
                raise ValueError('STUDY_MAP_CHANGED')
            return True

        enumeration_started = monotonic_ns()
        study = study_plane(current, selection, domain.box_wdh, padding_m=self.limits.planar_padding_m,
                            include_depth_up=depth_up)
        if row is None:
            manual_started = monotonic_ns()
            catalog = append_depth_up(current, study)
            catalog_id = freeze_catalog(folder, identity(wire), catalog, self.container,
                                        capture=asdict(observation.binding))
            pending = dict(report, catalog_id=catalog_id, diagnostic='SEARCH_PENDING')
            publish_catalog(folder, pending)
            marker = folder/'summary.tmp'
            dump(marker, pending)
            marker.replace(folder/'summary.json')
            ready = monotonic_ns()
            report.update(catalog_id=catalog_id, catalog_ns=ready - enumeration_started,
                          enumeration_started_ns=enumeration_started, catalog_ready_ns=ready,
                          manual_catalog_ns=ready - manual_started)
        dump(folder/'shortlist.json', [asdict(p) for p in study.shortlist])
        body = BoundPlacementAdmission(current.surface, current.volume, self.container,
            release_gap_m=PLACE_RELEASE_GAP_M, obstacle_margin_xyz=(self.margin,self.margin,self.vertical_margin))
        body.surface = _placement_surface(current.surface)[0]
        reference = Transform.from_matrix(self.model.urdf.tcp(list(request.start_joints), self.model.path))
        phases = partial(provider.phases, current, owner_id=e.restored_owner, stage='search')

        def attempt(target):
            directed = DirectedStudy(study, target, body, phases, manual=row is not None)
            inputs = PreparationInputs(snapshot, domain, (target.placement(),), reference, self.pickup_id,
                                       observation, directed_study=directed)
            response = PrepareJointOperationV2.Response()
            self.preparation.prepare(request, response, inputs, deadline=deadline, revalidate=refresh)
            trace = json.loads(response.trace_json)
            reason = response.reason
            if reason == 'SEARCH_INCOMPLETE' and row is not None:
                reason = manual_failure(trace)
            elif reason == 'SEARCH_INCOMPLETE':
                reason = next((event[2] for event in trace if event[1] in (
                    'LOCAL_EVIDENCE_REFUSED', 'WHOLE_CHAIN_CERTIFICATION_REFUSED')), reason)
            with (folder/'attempts.jsonl').open('a') as stream:
                print(json.dumps(dict(target=asdict(target), reason=reason, elapsed_s=response.elapsed_s,
                                      trace=trace), allow_nan=False), file=stream)
            if response.reason.startswith('INVALID_PREPARATION_INPUT'):
                raise ValueError(response.reason)
            return directed.result, reason

        def verified_result(target, plan, candidate):
            proof = {}
            try:
                recheck(self, provider, current, baseline, snapshot, target, plan, candidate, deadline, folder, proof)
                refresh(None, deadline)
            finally:
                dump(folder/'validation.json', proof)
            if monotonic() >= deadline:
                return StudyResult(diagnostic='SEARCH_INCOMPLETE')
            offset = plan.world_from_pick_box.inverse().compose(plan.world_from_pick_tool)
            p = target.proposal
            report.update(window_key=p.window.key, pose_id=p.window.pose_id, heading=target.heading,
                plan_digest=plan.plan_digest, attachment_sha256=plan.predicted_attachment.digest(),
                candidate_id=candidate.candidate_id, coverage=p.coverage, margin_m=p.margin_m,
                contact_margin_m=p.contact_margin_m, production_reason=p.production_reason,
                settled=p.window.center, release=self.container.inverse().compose(plan.world_from_place_box).translation,
                offset=offset.translation, validation=proof)
            if row is not None:
                # Revalidate the immutable choice and expiry after long native work.
                if lookup(folder.parent.parent, wire) != row:
                    raise ValueError('STUDY_CANDIDATE_STALE')
                path = project_path(plan, self.model)
                if monotonic() >= deadline:
                    return StudyResult(diagnostic='SEARCH_INCOMPLETE')
                dump(folder/'path.json', path)
                settled = plan.world_from_settled_box
                report.update(path=path, settled_quaternion_xyzw=settled.quaternion_xyzw, display=dict(center=settled.translation,
                    corners=corners(settled, study.dimensions), coverage=p.coverage,
                    release=plan.world_from_place_box.translation))
                return StudyResult(diagnostic='STUDY_CANDIDATE_VERIFIED')
            return StudyResult(diagnostic='STUDY_VERIFIED', segments=[
                StudySegment(stage=leg.name, diagnostic='NATIVE_RECHECK_VERIFIED', waypoint_count=len(leg.knots),
                             duration_s=leg.knots[-1].time_from_start_ns/1e9) for leg in plan.legs])

        if row is not None:
            dump(folder/'target.json', row)
            target = resolve_target(row, study)
            report.update(production_reason=target.proposal.production_reason,
                          pose_id=target.proposal.window.pose_id, heading=target.heading)
            result, reason = attempt(target)
            if not result:
                return StudyResult(diagnostic=reason or 'SEARCH_INCOMPLETE')
            return verified_result(target, *result)

        chosen = compare(study, attempt, report,
                         lambda: monotonic()+self.preparation.planner.reserve_s >= deadline)
        if not chosen:
            return StudyResult(diagnostic='SEARCH_INCOMPLETE' if study.ranked else 'NO_GEOMETRIC_WINDOW')
        return verified_result(*chosen)


def main():
    rclpy.init()
    node = StudyNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
