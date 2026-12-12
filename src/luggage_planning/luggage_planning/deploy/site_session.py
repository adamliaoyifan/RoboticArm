"""Offline H4 verification over H3 effects. No command or signing capability."""
from hashlib import sha256
import json
import math

from luggage_planning.deploy.hardware_cycle import HardwareCycle
from luggage_planning.joint_operation import cycle
from luggage_planning.joint_operation.box_ledger import BoxReceipt


def canonical(value):
    return json.dumps(value, sort_keys=True, allow_nan=False, separators=(',', ':')).encode()


def digest(value):
    return sha256(canonical(value)).hexdigest()


def identity(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError('SITE_IDENTITY_REQUIRED')
    return value


def positive(value):
    if type(value) is not int or value <= 0:
        raise ValueError('POSITIVE_INTEGER_REQUIRED')
    return value


def require_fields(actual, expected, reason):
    for key, value in expected.items():
        if type(actual.get(key)) is not type(value) or actual[key] != value:
            raise ValueError(reason + ':' + key)


def fields(row, *keys):
    return {k: row[k] for k in keys}


SESSION = ('session_id', 'operator_id', 'owner_id', 'scene_revision', 'geometry_hash',
           'calibration_sha256', 'epoch')
MAP = ('revision', 'observed_revision', 'content_sha256', 'stamp_ns')
PLAN = ('arrival_id', 'request_id', 'observation_id', 'generation', 'plan_digest', 'certificate_id')


def preview(handoff):
    """A prior preview is evidence only. It cannot establish live map freshness."""
    if handoff['status'] != 'PREVIEW_READY':
        raise ValueError('H2_PREVIEW_REQUIRED')
    for key in (*SESSION, 'arrival_id', 'request_id', 'observation_id', 'plan_digest',
                'certificate_id', 'content_sha256', 'placement_mode'):
        identity(handoff[key])
    if type(handoff['generation']) is not int or handoff['generation'] < 0:
        raise ValueError('INVALID_GENERATION')
    for key in ('revision', 'observed_revision', 'stamp_ns'):
        positive(handoff[key])
    return dict(mode='preview', control='RECORDED_HANDOFF_ONLY', status=handoff['status'],
                map=fields(handoff, *MAP, *SESSION), current=fields(handoff, *PLAN, 'placement_mode'),
                next='RECHECK_LIVE_OWNER_AND_REQUEST_OPERATOR_CONFIRMATION',
                handoff_sha256=digest(handoff), authorized=False, execute_requests=0)


def verify_confirmation(data, *, handoff, instance_id, stamp_ns):
    """Check a historical operator event. No recorded field grants authority."""
    from luggage_planning.deploy.manual_handoff import check_control

    check_control(data, handoff['session_id'], handoff['owner_id'], handoff['operator_id'], handoff['epoch'])
    identity(data['challenge_id'])
    if data['action'] != 'ExecuteJointOperationV2':
        raise ValueError('EXPLICIT_CONFIRMATION_REQUIRED')
    require_fields(data, dict(instance_id=instance_id, handoff_sha256=digest(handoff),
                              **fields(handoff, *SESSION, *PLAN, *MAP)), 'CONFIRMATION_MISMATCH')
    if not positive(data['issued_ns']) <= stamp_ns < positive(data['expires_ns']):
        raise ValueError('CONFIRMATION_EXPIRED_OR_NOT_YET_VALID')


def _vector(values, size):
    return (isinstance(values, list) and len(values) == size
            and all(type(v) in (int, float) and math.isfinite(v) for v in values))


def measured_effects(row, handoff):
    """Historical poses are in world, joint angles in canonical S20 order."""
    require_fields(row, fields(handoff, *SESSION, *PLAN), 'EFFECT_IDENTITY_MISMATCH')
    for key in ('release_world', 'settled_world'):
        pose = row[key]
        if (not _vector(pose['translation'], 3) or not _vector(pose['quaternion_xyzw'], 4)
                or not math.isclose(math.hypot(*pose['quaternion_xyzw']), 1., abs_tol=1e-6)):
            raise ValueError('MEASURED_WORLD_POSE_REQUIRED:' + key)
    if not _vector(row['joints_rad'], 6):
        raise ValueError('JOINT_OBSERVATION_REQUIRED')
    for key in ('returned', 'support_confirmed', 'neighbors_unchanged', 'settled'):
        if row[key] is not True:
            raise ValueError('SITE_EFFECT_UNCONFIRMED:' + key)
    identity(row['support_id'])
    identity(row['receipt_id'])


def research_metrics(row):
    """NP-v1 N3 thresholds are descriptive only and never authorize a placement."""
    if row is None:
        return dict(status='not_evaluated')
    limits = dict(settle_s=5., tail_linear_peak_m_s=.02, tail_angular_peak_rad_s=.05,
                  target_error_m=.02, tilt_deg=5., neighbor_translation_m=.01,
                  neighbor_rotation_deg=3.)
    for key in (*limits, 'tail_duration_s'):
        value = row.get(key)
        if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
            return dict(status='not_evaluated')
    if row['tail_duration_s'] < .5 or any(type(row.get(k)) is not bool for k in ('support', 'contained')):
        return dict(status='not_evaluated')
    failures = [key for key, limit in limits.items() if row[key] > limit]
    failures.extend(k for k in ('support', 'contained') if not row[k])
    return dict(status='fail' if failures else 'pass', failures=failures)


class SiteReplay:
    """Single forward pass. Any fault stops iteration in the owning reader."""

    def __init__(self, initial, instance_id, record):
        preview(initial)
        self.instance = identity(instance_id)
        self.session = fields(initial, *SESSION)
        self.current = fields(initial, *MAP)
        self.cycle = HardwareCycle(initial['epoch'], initial['revision'], record=record)
        self.handoff = None
        self.confirmation = None
        self.effects = None
        self.last_ns = 0
        self.used = set()
        self.prepared_ns = self.dispatched_ns = 0
        self.plans = set()
        self.observations = set()

    def _confirmed(self, row):
        if self.cycle.state.phase is not cycle.Phase.PREPARED or self.confirmation is not None:
            raise ValueError('DUPLICATE_OR_UNEXPECTED_CONFIRMATION')
        data = row['data']
        verify_confirmation(data, handoff=self.handoff, instance_id=self.instance, stamp_ns=self.last_ns)
        if data['issued_ns'] < self.prepared_ns:
            raise ValueError('CONFIRMATION_PREDATES_PREPARE')
        if data['challenge_id'] in self.used:
            raise ValueError('AUTHORIZATION_REUSED')
        self.used.add(data['challenge_id'])
        self.confirmation = data

    def _execution(self, dispatch, previous_ns):
        if self.confirmation is None:
            raise ValueError('EXPLICIT_CONFIRMATION_REQUIRED')
        require_fields(dispatch, fields(self.confirmation, 'challenge_id', 'instance_id',
                                        *SESSION, *PLAN, *MAP), 'DISPATCH_IDENTITY_MISMATCH')
        stamp = positive(dispatch['dispatch_ns'])
        if not previous_ns <= stamp <= self.last_ns or stamp >= self.confirmation['expires_ns']:
            raise ValueError('STALE_DISPATCH_CONFIRMATION')
        self.dispatched_ns = stamp
        self.confirmation = None

    def accept(self, row, *, handoff=None, after=None, effects=None):
        previous_ns = self.last_ns
        self.last_ns = positive(row['stamp_ns'])
        if self.last_ns < previous_ns:
            raise ValueError('EVENT_TIME_REVERSED')
        require_fields(row, dict(instance_id=self.instance, **fields(self.session, 'owner_id', 'session_id')),
                       'SESSION_RESTART_OR_OWNER_CHANGE')
        name, data = row['event'], row['data']
        if name == 'Confirmed':
            return self._confirmed(row)
        types = {t.__name__: t for t in (cycle.Arrived, cycle.Prepared, cycle.Executed, cycle.Observed,
                                         cycle.Returned, cycle.Recorded, cycle.Cancelled)}
        if name not in types:
            raise ValueError('UNKNOWN_OR_RESTART_EVENT')
        event = types[name](**data)
        receipt = None
        if isinstance(event, cycle.Arrived):
            if positive(event.index) != len(self.cycle.ledger.receipts) + 1:
                raise ValueError('ARRIVAL_SEQUENCE_MISMATCH')
            preview(handoff)
            require_fields(handoff, dict(**self.session, **self.current, arrival_id=event.arrival_id),
                           'HANDOFF_OR_MAP_MISMATCH')
            self.handoff = handoff
        elif isinstance(event, cycle.Prepared):
            require_fields(data, fields(self.handoff, 'arrival_id', 'request_id', 'epoch', 'revision'),
                           'PREPARE_HANDOFF_MISMATCH')
            if self.last_ns < self.current['stamp_ns']:
                raise ValueError('PREPARE_PREDATES_MAP')
            plan = self.handoff['plan_digest']
            observation = (self.handoff['observation_id'], self.handoff['generation'])
            if plan in self.plans or observation in self.observations:
                raise ValueError('STALE_PLAN_OR_OBSERVATION')
            self.prepared_ns = self.last_ns
            self.plans.add(plan)
            self.observations.add(observation)
        elif isinstance(event, cycle.Executed):
            self._execution(row['dispatch'], previous_ns)
        elif isinstance(event, cycle.Observed):
            require_fields(after, fields(self.session, 'geometry_hash', 'scene_revision', 'epoch'),
                           'OBSERVED_SOURCE_CHANGED')
            require_fields(data, fields(after, 'epoch', 'revision'), 'OBSERVED_MAP_MISMATCH')
            if (not self.dispatched_ns < after['stamp_ns'] <= self.last_ns
                    or any(positive(after[k]) <= self.current[k] for k in ('stamp_ns', 'observed_revision'))):
                raise ValueError('FRESH_POST_RELEASE_MAP_REQUIRED')
            self.current = fields(after, *MAP)
        elif isinstance(event, cycle.Returned):
            measured_effects(effects, self.handoff)
            require_fields(effects['post_map'], self.current, 'EFFECT_MAP_MISMATCH')
            self.effects = effects
        elif isinstance(event, cycle.Recorded):
            receipt = BoxReceipt(**row['receipt'])
            if self.effects is None or receipt.receipt_id != self.effects['receipt_id']:
                raise ValueError('EFFECT_RECEIPT_MISMATCH')
            self.effects = None
        state = self.cycle.accept(event, receipt=receipt)
        if state.phase is cycle.Phase.STOPPED:
            raise ValueError(state.reason)
        return state

    def finish(self):
        if self.cycle.state.phase is not cycle.Phase.READY or not self.cycle.ledger.receipts:
            raise ValueError('INCOMPLETE_H3_STREAM:' + self.cycle.state.phase.value)
        return self.cycle.ledger.report()
