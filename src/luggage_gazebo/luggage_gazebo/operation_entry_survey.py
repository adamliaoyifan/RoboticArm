"""ROS driver adapter for one entry survey, before any pickup/Prepare call.

Uses existing map leases, verified-empty owner and guarded observation motion.
The survey holds no second map and creates no geometric or free-space prior.
"""
from dataclasses import asdict
import json
import time

from luggage_gazebo.entry_survey import EntrySurveySettings, run_entry_survey
from luggage_gazebo.operation_initialization import begin_initialization
from luggage_gazebo.startup_observation import APERTURE_VIEW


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
    def __init__(self, host):
        self.host = host
        self.context = None
        self.epoch = None
        self.verification_applied = False

    def begin(self, deadline):
        self.context = self.host.stage('map_initialization',
            lambda: begin_initialization(self.host, deadline=deadline))
        self.epoch = self.context.epoch

    def record(self, detail):
        self.host.record('entry_survey.json', json.dumps(detail, sort_keys=True).encode())

    def capture(self, deadline):
        host = self.host
        limit = min(deadline, time.monotonic()+15.)
        validity = host.map_session.validity(deadline=limit, stage='entry_survey_validity')
        if validity.epoch != self.epoch:
            raise RuntimeError('ENTRY_SURVEY_EPOCH_CHANGED')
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
            deadline=limit, require_latest=False)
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
        if (current.state != 'VALID' or current.epoch != self.epoch
                or current.generation != source.validity_generation):
            raise RuntimeError('ENTRY_SURVEY_VALIDITY_CHANGED')
        if self.context.verification is not None:
            self.context.verification.admit_session(scene_revision=host.launch['scene_revision'],
                geometry_hash=descriptor['geometry_hash'], now_ns=host.get_clock().now().nanoseconds)
        # Capture transport already archives each leased ReadCells response;
        # these identities join that lossless volume to each coverage report.
        return snapshot

    def observe(self, context, deadline):
        self.host.stage('entry_survey_view', lambda: self.host.observe_pose(APERTURE_VIEW,
            protect_unknown_interior=True, initialization=context, deadline=deadline))

    def return_to_pick(self, deadline):
        self.host.stage('entry_survey_return_pick', lambda: self.host.observe_pose(
            self.host.launch['resolved']['observe_pose_name'], require_uld_observation=False,
            protect_unknown_interior=True, deadline=deadline, planning_attempts=1))


def initialize_with_entry_survey(host):
    validate_entry_survey_options(host)
    settings = EntrySurveySettings.load(host.args.entry_survey_config)
    host.record('entry_survey_config.json', json.dumps(asdict(settings), sort_keys=True).encode())
    return run_entry_survey(EntrySurveyPorts(host), settings)
