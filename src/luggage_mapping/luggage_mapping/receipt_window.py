"""Fresh O free-cell transitions, proved by a complete observation interval.

The snapshot's global maximum acquisition stamp cannot date an individual cell
when several sensors integrate asynchronously. Every INTEGRATED revision in a
bounded interval must therefore have its own post-settle receipt. This module
grants temporal evidence only, not physical free-space accuracy or permission
to remove another collision representation's uncertainty allowance.
"""
from collections import OrderedDict
from dataclasses import asdict, dataclass
import hashlib
import json
import math
import threading

from luggage_mapping.regions import NativeGrid
from luggage_mapping.snapshot import MapSnapshot, require_surface_volume_binding
from luggage_mapping.source import OperationMapSource


IDENTITY_FIELDS = (
    'epoch', 'geometry_hash', 'config_digest', 'clock_domain',
    'initialization_id', 'declared_by', 'initialization_stamp_ns', 'verified_empty_sha256',
)
LEGAL_STATE_SOURCES = {0: (0,), 1: (1, 2, 4), 2: (1, 3, 5)}


def _fixed_identity(value):
    return tuple(str(getattr(value, name)) if name == 'epoch' else getattr(value, name)
                 for name in IDENTITY_FIELDS)


@dataclass(frozen=True)
class IntegratedReceipt:
    sensor_id: str
    observation_id: str
    input_stamp_ns: int
    observed_revision: int
    map_revision: int
    last_integrated_stamp_ns: int
    identity: tuple

    def record(self):
        return dict(sensor_id=self.sensor_id, observation_id=self.observation_id,
            input_stamp_ns=self.input_stamp_ns, observed_revision=self.observed_revision,
            map_revision=self.map_revision, last_integrated_stamp_ns=self.last_integrated_stamp_ns,
            identity=dict(zip(IDENTITY_FIELDS, self.identity)))


@dataclass(frozen=True)
class FreshFreeTransitions:
    qualified: bool
    reason: str
    cleared_indices: tuple = ()
    receipts: tuple = ()
    window_sha256: str = ''

    def record(self):
        return dict(qualified=self.qualified, reason=self.reason,
            cleared_indices=list(self.cleared_indices),
            receipts=[receipt.record() for receipt in self.receipts], window_sha256=self.window_sha256)


def _validate_snapshot(snapshot):
    if type(snapshot) is not MapSnapshot or type(snapshot.source) is not OperationMapSource:
        raise ValueError('FRESH_FREE_TYPED_SNAPSHOT_REQUIRED')
    if snapshot.source.producer != 'observer':
        raise ValueError('FRESH_FREE_OBSERVER_ONLY')
    volume = snapshot.volume
    if volume.source != snapshot.source:
        raise ValueError('FRESH_FREE_VOLUME_SOURCE_MISMATCH')
    require_surface_volume_binding(snapshot.surface, volume)
    grid = NativeGrid(volume.resolution_m, volume.origin_container, volume.dimensions_xyz)
    count = math.prod(grid.dimensions_xyz)
    if (type(volume.states) is not bytes or len(volume.states) != count
            or type(volume.evidence_sources) is not bytes or len(volume.evidence_sources) != count
            or type(volume.active) is not tuple or len(volume.active) != count):
        raise ValueError('FRESH_FREE_COMPLETE_PROVENANCE_REQUIRED')
    for state, evidence, active in zip(volume.states, volume.evidence_sources, volume.active):
        if (type(active) is not bool or state not in LEGAL_STATE_SOURCES
                or evidence not in LEGAL_STATE_SOURCES[state]
                or (not active and (state != 0 or evidence != 0))
                or (evidence == 2 and not snapshot.source.initialization_id)
                or (evidence == 4 and not snapshot.source.verified_empty_sha256)):
            raise ValueError('FRESH_FREE_INVALID_CELL_PROVENANCE')
    raw_free = volume.cargo_sensor_free_indices
    if (len(set(raw_free)) != len(raw_free) or any(type(i) is not int or not 0 <= i < count
            or volume.evidence_sources[i] != 5 for i in raw_free)):
        raise ValueError('FRESH_FREE_INVALID_CARGO_PROVENANCE')
    return grid


class ObservationReceiptWindow:
    """Thread-safe bounded receipts; loss disables this proof, never map reads.

    O increments observed_revision once per integrated acquisition, even when
    no cell changes. Duplicate/rejected acquisitions do not advance it. Receipt
    arrival order can differ from fusion order; interval lookup uses revisions.
    """

    def __init__(self, max_receipts=4096):
        if type(max_receipts) is not int or not 1 <= max_receipts <= 65536:
            raise ValueError('BOUNDED_RECEIPT_WINDOW_REQUIRED')
        self.max_receipts = max_receipts
        self._receipts = OrderedDict()
        self._lock = threading.Condition()
        self._malformed = False
        self._active_epoch = None
        self._malformed_epochs = set()

    def bind_epoch(self, epoch):
        """Only a successfully admitted owner lease may establish/reset epoch.

        Sensor callbacks cannot heal malformed evidence. An unidentifiable bad
        receipt poisons the current epoch; first binding does not erase it.
        """
        epoch = int(epoch)
        if epoch <= 0:
            raise ValueError('POSITIVE_OWNER_EPOCH_REQUIRED')
        with self._lock:
            if self._active_epoch is not None and epoch < self._active_epoch:
                raise ValueError('RECEIPT_OWNER_EPOCH_REGRESSED')
            if self._active_epoch is not None and epoch > self._active_epoch:
                self._malformed = False
                self._malformed_epochs = {e for e in self._malformed_epochs if e >= epoch}
                self._receipts = OrderedDict((k, v) for k, v in self._receipts.items()
                                             if int(k[0]) >= epoch)
            self._active_epoch = epoch

    def add(self, message):
        """Consume existing UpdateReceipt messages without storing ROS aliases."""
        if getattr(message, 'status', None) != 'INTEGRATED':
            return
        try:
            identity = message.identity
            receipt = IntegratedReceipt(message.sensor_id, message.observation_id,
                message.input_stamp_ns, identity.observed_revision, identity.map_revision,
                identity.last_integrated_stamp_ns, _fixed_identity(identity))
            if (not receipt.sensor_id or not receipt.observation_id
                    or any(type(value) is not int or value <= 0 for value in (
                        identity.epoch, receipt.input_stamp_ns, receipt.observed_revision,
                        receipt.last_integrated_stamp_ns))
                    or type(receipt.map_revision) is not int or receipt.map_revision < 0
                    or receipt.input_stamp_ns > receipt.last_integrated_stamp_ns):
                raise ValueError('INVALID_INTEGRATED_RECEIPT')
        except (AttributeError, TypeError, ValueError):
            with self._lock:
                identity = getattr(message, 'identity', None)
                epoch = getattr(identity, 'epoch', None)
                revision = getattr(identity, 'observed_revision', None)
                if type(epoch) is int and epoch > 0:
                    if self._active_epoch is not None and epoch < self._active_epoch:
                        return
                    if type(revision) is int and revision > 0:
                        self._receipts[(str(epoch), revision)] = None
                        while len(self._receipts) > self.max_receipts:
                            self._receipts.popitem(last=False)
                    elif len(self._malformed_epochs) < self.max_receipts:
                        self._malformed_epochs.add(epoch)
                    else:
                        self._malformed = True  # Bounded metadata; fail closed.
                else:
                    self._malformed = True
            return
        key = (receipt.identity[0], receipt.observed_revision)
        with self._lock:
            if key in self._receipts:
                if self._receipts[key] != receipt:
                    self._receipts[key] = None  # Conflicting revisions cannot heal by replay.
                return
            self._receipts[key] = receipt
            self._lock.notify_all()
            while len(self._receipts) > self.max_receipts:
                self._receipts.popitem(last=False)

    def wait_for_integration(self, source, minimum_stamp_ns, after_revision, timeout_s):
        """Hint only. Do not authorize adoption or infer individual cell ages."""
        identity = _fixed_identity(source)

        def ready():
            for receipt in reversed(self._receipts.values()):
                if (receipt is not None and receipt.observed_revision > after_revision
                        and receipt.last_integrated_stamp_ns >= minimum_stamp_ns
                        and receipt.identity == identity):
                    return receipt
            return None

        with self._lock:
            return self._lock.wait_for(ready, timeout=timeout_s)

    def qualified_free_transitions(self, baseline_snapshot, final_snapshot, settled_stamp_ns):
        """Return x-fastest changed-cell indices or a closed refusal.

        Unchanged old sensor-free cells never qualify, even with a new global
        stamp. All uncertainty/occupied/inactive/out-of-grid regions remain
        outside this output. Consumers separately qualify spatial error bounds.
        """
        def refused(reason, receipts=()):
            return FreshFreeTransitions(False, reason, receipts=receipts)
        try:
            if type(settled_stamp_ns) is not int or settled_stamp_ns <= 0:
                raise ValueError('FRESH_FREE_POSITIVE_SETTLED_STAMP_REQUIRED')
            before_grid = _validate_snapshot(baseline_snapshot)
            after_grid = _validate_snapshot(final_snapshot)
            before, after = baseline_snapshot.source, final_snapshot.source
            if (_fixed_identity(before) != _fixed_identity(after)
                    or (before.scene_revision, before.validity_generation) !=
                       (after.scene_revision, after.validity_generation)):
                raise ValueError('FRESH_FREE_SOURCE_IDENTITY_CHANGED')
            if before_grid != after_grid or baseline_snapshot.volume.active != final_snapshot.volume.active:
                raise ValueError('FRESH_FREE_GRID_CHANGED')
            if (after.observed_revision <= before.observed_revision
                    or after.map_revision < before.map_revision
                    or after.last_integrated_stamp_ns < before.last_integrated_stamp_ns):
                raise ValueError('FRESH_FREE_NO_FORWARD_OBSERVATION_WINDOW')
            if after.observed_revision - before.observed_revision > self.max_receipts:
                raise ValueError('FRESH_FREE_RECEIPT_WINDOW_EXCEEDED')
        except (ValueError, TypeError, AttributeError, KeyError) as error:
            return refused(str(error))
        with self._lock:
            if self._malformed or int(before.epoch) in self._malformed_epochs:
                return refused('FRESH_FREE_MALFORMED_RECEIPT')
            keys = [(before.epoch, revision) for revision in
                    range(before.observed_revision + 1, after.observed_revision + 1)]
            if any(key not in self._receipts for key in keys):
                return refused('FRESH_FREE_RECEIPT_GAP')
            receipts = tuple(self._receipts[key] for key in keys)
        if any(receipt is None for receipt in receipts):
            return refused('FRESH_FREE_RECEIPT_CONFLICT')
        previous_map, previous_stamp = before.map_revision, before.last_integrated_stamp_ns
        for receipt in receipts:
            if receipt.identity != _fixed_identity(before):
                return refused('FRESH_FREE_RECEIPT_IDENTITY_CHANGED', receipts)
            if receipt.input_stamp_ns <= settled_stamp_ns:
                return refused('FRESH_FREE_PRE_SETTLE_ACQUISITION', receipts)
            if (not previous_map <= receipt.map_revision <= after.map_revision
                    or not previous_stamp <= receipt.last_integrated_stamp_ns <= after.last_integrated_stamp_ns):
                return refused('FRESH_FREE_RECEIPT_REVISION_MISMATCH', receipts)
            previous_map, previous_stamp = receipt.map_revision, receipt.last_integrated_stamp_ns
        if previous_stamp != after.last_integrated_stamp_ns:
            return refused('FRESH_FREE_FINAL_ACQUISITION_MISMATCH', receipts)
        a, b = baseline_snapshot.volume, final_snapshot.volume
        if any(old == 3 and new != 3 for old, new in zip(a.evidence_sources, b.evidence_sources)):
            return refused('FRESH_FREE_IMMUTABLE_STRUCTURE_CHANGED', receipts)
        old_raw_free = set(a.cargo_sensor_free_indices)
        new_raw_free = set(b.cargo_sensor_free_indices)
        indices = tuple(index for index, (old, old_source, new, new_source, active) in
            enumerate(zip(a.states, a.evidence_sources, b.states, b.evidence_sources, b.active))
            if active and not ((old, old_source) == (1, 1) or index in old_raw_free)
            and ((new, new_source) == (1, 1) or index in new_raw_free))
        material = dict(baseline_source=asdict(before), final_source=asdict(after),
            settled_stamp_ns=settled_stamp_ns, receipts=[receipt.record() for receipt in receipts],
            cleared_indices=indices)
        digest = hashlib.sha256(json.dumps(material, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
        return FreshFreeTransitions(True, 'FRESH_SENSOR_FREE_TRANSITIONS', indices, receipts, digest)
