"""Credits follow actual support, independently of the proposal generator phase.

Generation can advance while a batch still contains earlier floor proposals.
Only this ledger owns reserved credits; batches and retries never reset them.
"""
from contextlib import contextmanager
import math

from .batch_schedule import BatchSearchSchedule
from .search_schedule import pose_key


class LayerBudgetSchedule(BatchSearchSchedule):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.dispatch_layer = 'floor'
        self.layer_used = {}
        self.reserve_released = False
        self.pose_layers = {}

    def configure(self, **kwargs):
        super().configure(**kwargs)
        self.layer_used = {layer: dict.fromkeys(self.limits, 0) for layer in ('floor', 'upper')}

    def remaining_for(self, resource, layer):
        if layer not in self.layer_used:
            raise ValueError('ACTUAL_SUPPORT_LAYER_REQUIRED')
        remaining = self.limits[resource] - self.used[resource]
        if layer == 'floor' and self.upper_present and not self.reserve_released:
            floor_cap = self.limits[resource] - math.ceil(self.limits[resource] / 5)
            remaining = min(remaining, floor_cap - self.layer_used['floor'][resource])
        return max(0, remaining)

    def limit(self, resource):
        # Existing workflow checks compare total usage with this threshold.
        return self.used[resource] + self.remaining_for(resource, self.dispatch_layer)

    def credit_reason(self):
        # Producer phase is not a consumer. Exhausting floor credits must still
        # permit the generator to visit upper streams and preserve their rows.
        return next((name.upper() + '_CAP' for name in self.limits
                     if self.used[name] >= self.limits[name]), None)

    def dispatch_exhausted(self):
        return self.credit_reason()

    def take(self, resource, *, layer=None):
        layer = self.dispatch_layer if layer is None else layer
        if not self.remaining_for(resource, layer):
            self.trace.append(('layer_credit_refused', resource, layer, dict(self.used)))
            return False
        self.used[resource] += 1
        self.layer_used[layer][resource] += 1
        return True

    def admit_pose(self, pose, *, layer=None):
        layer = self.dispatch_layer if layer is None else layer
        key = pose_key(pose)
        if key in self.poses:
            if self.pose_layers[key] != layer:
                raise ValueError('POSITION_SUPPORT_LAYER_CHANGED')
            return True
        if not self.take('slots', layer=layer):
            return False
        self.poses.add(key)
        self.pose_layers[key] = layer
        return True

    def work_deadline(self, layer):
        if layer == 'floor' and self.upper_present and not self.reserve_released:
            return min(self.deadline, self.floor_deadline)
        return self.deadline

    def position_needs_slot(self, position):
        for _, target in position.alternatives:
            pose = getattr(target, 'container_from_box', None)
            if pose is not None and pose_key(pose) in self.poses:
                return False
        return True

    def position_ready(self, position):
        layer = position.layer
        return (self.clock() < self.work_deadline(layer)
                and self.remaining_for('native', layer) > 0
                and (not self.position_needs_slot(position) or self.remaining_for('slots', layer) > 0)
                and self.remaining_for('branches', layer) > 0)

    def select_positions(self, ordered, *, exhausted):
        if (exhausted and not any(p.layer == 'upper' for p in ordered)
                and not self.reserve_released):
            self.reserve_released = True
            self.trace.append(('upper_reserve_released', 'SOURCES_AND_PENDING_UPPER_EXHAUSTED',
                               dict(self.used), self.clock()))
        ready = []
        has_positions = False
        planned = {layer: dict.fromkeys(self.limits, 0) for layer in ('floor','upper')}
        for position in ordered:
            has_positions = True
            if not self.position_ready(position):
                continue
            layer = position.layer
            resources = ('native','branches') + (('slots',) if self.position_needs_slot(position) else ())
            if any(planned[layer][name] >= self.remaining_for(name,layer) for name in resources):
                continue
            ready.append(position)
            for name in resources:
                planned[layer][name] += 1
        # A fully screened/pruned generation batch proves no credit shortage.
        # Keep producer cursors alive for subsequent bounded visits. Only an
        # actual retained position blocked by this layer can request handoff.
        if has_positions and not ready and not exhausted and not self.credit_reason():
            self.request_phase_yield('ACTUAL_LAYER_ALLOWANCE_EXHAUSTED')
        return ready

    @contextmanager
    def for_position(self, position):
        previous_layer, previous_deadline = self.dispatch_layer, self.active_deadline
        self.dispatch_layer = position.layer
        self.active_deadline = self.work_deadline(position.layer)
        try:
            yield
        finally:
            self.dispatch_layer, self.active_deadline = previous_layer, previous_deadline

    def record(self):
        result = super().record()
        result.update(policy='actual-support-layer-v1', consumed_by_layer=self.layer_used,
                      upper_reserve_released=self.reserve_released)
        return result
