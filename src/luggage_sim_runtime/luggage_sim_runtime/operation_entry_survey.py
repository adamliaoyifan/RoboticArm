"""ROS driver adapter for one entry survey, before any pickup/Prepare call.

Uses existing map leases, verified-empty owner and guarded observation motion.
The survey holds no second map and creates no geometric or free-space prior.
"""
from collections import OrderedDict
from dataclasses import asdict
import json
import threading
import time

from luggage_mapping.observer import (CaptureRetry, ObservationPageHandleLost,
                                      can_retry_handle_loss, capture_validity_error)
from luggage_sim_runtime.entry_survey import (EntrySurveySettings, EntryViewEvidence,
    require_fresh_view_evidence, run_entry_survey)
from luggage_sim_runtime.operation_initialization import begin_initialization
from luggage_sim_runtime.startup_observation import APERTURE_VIEW


RECEIPT_IDENTITY_FIELDS = ('epoch', 'map_revision', 'observed_revision',
    'last_integrated_stamp_ns', 'geometry_hash', 'config_digest', 'clock_domain',
    'initialization_id', 'declared_by', 'initialization_stamp_ns',
    'verified_empty_sha256')


def receipt_fingerprint(receipt):
    return ((receipt.sensor_id, receipt.observation_id, receipt.input_stamp_ns),
            tuple(getattr(receipt.identity, field) for field in RECEIPT_IDENTITY_FIELDS))


def validate_entry_survey_options(host):
    if host.args.map_initialization not in ('observed-only', 'verified-empty'):
        raise ValueError('ENTRY_SURVEY_REQUIRES_OBSERVED_OR_VERIFIED_MAP')
    if host.map_backend != 'observer':
        raise ValueError('ENTRY_SURVEY_REQUIRES_OBSERVER')
    sensors = host.launch.get('observer_inputs', {})
    expected = dict(rgbd=['rgbd'], lidar=['lidar'], rgbd_lidar=['rgbd', 'lidar'])
    if (sensors.get('selected') not in expected
            or sensors.get('integrated_sensors') != expected[sensors['selected']]):
        raise ValueError('ENTRY_SURVEY_SENSOR_CONFIGURATION_INVALID')
    if getattr(host.args, 'views', None) or getattr(host.args, 'view_poses', None):
        raise ValueError('ENTRY_SURVEY_OWNS_INITIAL_VIEWS')
    recovery = host.pickup_preparation.settings
    if recovery is not None and recovery.max_container_view_jobs:
        raise ValueError('ENTRY_SURVEY_REQUIRES_ZERO_REACTIVE_CONTAINER_VIEWS')


class EntrySurveyPorts:
    def __init__(self, host, *, strict_per_view_evidence=False):
        self.host = host
        self.strict_per_view_evidence = strict_per_view_evidence
        self.context = None
        self.epoch = None
        self.verification_applied = False
        if strict_per_view_evidence:
            from rclpy.qos import qos_profile_sensor_data
            from uld_occ_observer.msg import UpdateReceipt
            self._receipts = OrderedDict()
            self._receipt_lock = threading.Lock()
            self._receipt_ready = threading.Event()
            self._receipt_subscription = host.create_subscription(UpdateReceipt,
                '/uld_occ_observer/receipts', self._remember_receipt, qos_profile_sensor_data)

    def _remember_receipt(self, receipt):
        if receipt.status != 'INTEGRATED':
            return
        key = (receipt.identity.epoch, receipt.identity.observed_revision)
        with self._receipt_lock:
            previous = self._receipts.get(key)
            if previous is None and key not in self._receipts:
                self._receipts[key] = receipt
            elif previous is not None and receipt_fingerprint(previous) != receipt_fingerprint(receipt):
                self._receipts[key] = None
            while len(self._receipts) > 4096:
                self._receipts.popitem(last=False)
        self._receipt_ready.set()

    def _receipt_for_revision(self, revision):
        with self._receipt_lock:
            return self._receipts.get((self.epoch, revision))

    def _wait_for_receipt(self, context, deadline):
        if type(context.arrival_stamp_ns) is not int or context.arrival_stamp_ns <= 0:
            raise RuntimeError('ENTRY_SURVEY_VIEW_ARRIVAL_STAMP_MISSING')
        baseline = 0 if context.snapshot is None else context.snapshot.source.observed_revision
        while time.monotonic() < deadline:
            with self._receipt_lock:
                matches = [revision for (epoch, revision), receipt in self._receipts.items()
                    if epoch == self.epoch and revision > baseline and receipt is not None
                    and receipt.input_stamp_ns > context.arrival_stamp_ns]
            if matches:
                return
            self._receipt_ready.wait(min(.05, max(0., deadline-time.monotonic())))
            self._receipt_ready.clear()
        raise TimeoutError('ENTRY_SURVEY_DEADLINE')

    def begin(self, deadline):
        self.context = self.host.stage('map_initialization',
            lambda: begin_initialization(self.host, deadline=deadline))
        self.epoch = self.context.epoch

    def record(self, detail):
        self.host.record('entry_survey.json', json.dumps(detail, sort_keys=True).encode())

    def capture(self, deadline, *, retry_lost_handle=True, retry=None):
        host = self.host
        limit = min(deadline, time.monotonic()+15.)
        validity = host.map_session.validity(deadline=limit, stage='entry_survey_validity')
        if validity.epoch != self.epoch:
            raise RuntimeError('ENTRY_SURVEY_EPOCH_CHANGED')
        if retry is not None and retry.discarded is not None and capture_validity_error(
                validity, host.map_port.config, self.epoch, retry.discarded.generation):
            raise RuntimeError('ENTRY_SURVEY_VALIDITY_CHANGED')
        if validity.state == 'BUILDING' and not self.verification_applied:
            return None
        if (validity.state != 'VALID' or validity.observed_revision <= 0
                or validity.last_integrated_stamp_ns <= 0):
            raise RuntimeError('ENTRY_SURVEY_OWNER_NOT_VALID')
        if self.context.verification is not None and not self.verification_applied:
            host.stage('apply_verified_empty', lambda: host.map_session.apply_verified_empty(
                self.context.verification, deadline=limit))
            self.verification_applied = True
        snapshot = host.map_port.capture(scene_revision=host.launch['scene_revision'],
            request_id='entry-survey', expected_epoch=self.epoch, expected_revision=None,
            deadline=limit, require_latest=False, retry_lost_handle=retry_lost_handle, retry=retry)
        source = snapshot.source
        config = host.map_port.config
        descriptor = config.descriptor()
        expected_origin = (-descriptor['length']/2, -descriptor['width']/2, descriptor['floor_z'])
        if (source.producer != 'observer' or source.epoch != str(self.epoch)
                or source.initialization_id or source.scene_revision != host.launch['scene_revision']
                or source.geometry_hash != descriptor['geometry_hash']
                or source.config_digest != config.config_digest
                or snapshot.volume.dimensions_xyz != config.dimensions_xyz
                or snapshot.volume.resolution_m != config.resolution_m
                or snapshot.volume.origin_container != expected_origin):
            raise RuntimeError('ENTRY_SURVEY_SNAPSHOT_IDENTITY_MISMATCH')
        if source.verified_empty_sha256 and not self.verification_applied:
            raise RuntimeError('ENTRY_SURVEY_UNEXPECTED_VERIFICATION')
        current = host.map_session.validity(deadline=limit, stage='entry_survey_capture_validity')
        if capture_validity_error(current, config, source.epoch, source.validity_generation):
            raise RuntimeError('ENTRY_SURVEY_VALIDITY_CHANGED')
        if self.context.verification is not None:
            self.context.verification.admit_session(scene_revision=host.launch['scene_revision'],
                geometry_hash=descriptor['geometry_hash'], now_ns=host.get_clock().now().nanoseconds)
        # Capture transport already archives each leased ReadCells response;
        # these identities join that lossless volume to each coverage report.
        return snapshot

    def observe(self, context, deadline):
        def observe_and_capture():
            self.host.observe_pose(APERTURE_VIEW, protect_unknown_interior=True,
                initialization=context, deadline=deadline)
            if self.strict_per_view_evidence:
                context.arrival_stamp_ns = self.host.get_clock().now().nanoseconds
                evidence = self._acquire_integrated_view(context, deadline)
                self.host.record('entry_survey_integrated_receipt', evidence.receipt)
                context.integrated_evidence = evidence
        self.host.stage('entry_survey_view', observe_and_capture)

    def capture_integrated_view(self, context, deadline):
        if getattr(context, 'integrated_evidence', None) is not None:
            return context.integrated_evidence
        return self._acquire_integrated_view(context, deadline)

    def _acquire_integrated_view(self, context, deadline):
        self._wait_for_receipt(context, deadline)
        # A lost handle and a missing receipt share the same two reads. Recheck
        # survey validity before the second lease instead of nesting retries.
        deadline = min(deadline, time.monotonic()+15.)
        retry = CaptureRetry()
        for read in range(2):
            try:
                snapshot = self.capture(deadline, retry_lost_handle=False, retry=retry)
            except ObservationPageHandleLost:
                if can_retry_handle_loss(attempt=read, expected_revision=None, deadline=deadline):
                    continue
                raise
            if snapshot is None:
                if read == 0:
                    continue
                raise RuntimeError('ENTRY_SURVEY_VIEW_SNAPSHOT_MISSING')
            receipt = self._receipt_for_revision(snapshot.source.observed_revision)
            if receipt is not None:
                evidence = EntryViewEvidence(snapshot, receipt)
                require_fresh_view_evidence(context.snapshot, evidence,
                    context.arrival_stamp_ns, context.epoch)
                return evidence
            if read == 0:
                continue
        raise RuntimeError('ENTRY_SURVEY_VIEW_RECEIPT_MISSING')

    def return_to_pick(self, deadline):
        self.host.stage('entry_survey_return_pick', lambda: self.host.observe_pose(
            self.host.launch['resolved']['observe_pose_name'], require_uld_observation=False,
            protect_unknown_interior=True, deadline=deadline, planning_attempts=1))


def initialize_with_entry_survey(host):
    validate_entry_survey_options(host)
    settings = EntrySurveySettings.load(host.args.entry_survey_config)
    host.record('entry_survey_config.json', json.dumps(asdict(settings), sort_keys=True).encode())
    return run_entry_survey(EntrySurveyPorts(host,
        strict_per_view_evidence=settings.strict_per_view_evidence), settings)
