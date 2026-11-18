"""Bounded carry/release transactions; ROS callbacks provide actuator ports.

The caller serializes transitions. This owner keeps release idempotency and
shares one deadline across replacement and native reconciliation. It never
provides planning geometry or retries ambiguous mutations.
"""
from dataclasses import dataclass
from copy import deepcopy
import time

from luggage_gazebo.rigid_attachment import (
    CARRY_PREPARATION_BUDGET_SEC, PHYSICAL_RELEASE_BUDGET_SEC, dynamic_carry_sdf,
)
from luggage_gazebo.simulation_release import release_model


@dataclass
class ReleaseAttempt:
    identity: tuple
    report: dict


class CarryTransitionCoordinator:
    def __init__(self, attachment, *, clock=time.monotonic):
        self.attachment = attachment
        self.clock = clock
        self._release_attempt = None

    def require_replaceable(self, model):
        if self.attachment is not None:
            self.attachment.require_replaceable(model)

    def prepare(self, model, *, carrying, sdf_factory, replace, record):
        """Reserve before replacing; confirm a native joint before carry."""
        deadline = self.clock() + CARRY_PREPARATION_BUDGET_SEC
        self.require_replaceable(model)
        sdf = sdf_factory()
        if self.attachment is not None:
            if carrying:
                sdf = dynamic_carry_sdf(sdf)
                self.attachment.reserve(model)
        report = replace(sdf, max(0., deadline - self.clock()))
        if self.attachment is not None and carrying:
            self.attachment.record_replacement(report)
        record(report)
        if report['success'] and self.attachment is not None and carrying:
            try:
                self.attachment.attach(model, deadline=deadline)
            except Exception as error:
                raise RuntimeError('RIGID_ATTACHMENT_UNCONFIRMED:' + str(error)) from error
        return report

    def release(self, *, model, generation, identity, sdf_factory, probe, delete, create):
        """Cache pending before mutation; duplicate requests return its result."""
        expected = (model, generation)
        if identity() != expected:
            return dict(success=False, reason='RELEASE_INSTANCE_MISMATCH')
        if self._release_attempt is not None and self._release_attempt.identity == expected:
            return deepcopy(self._release_attempt.report)
        attempt = ReleaseAttempt(expected, dict(success=False, reason='RELEASE_PENDING_OR_UNRESOLVED'))
        self._release_attempt = attempt
        deadline = self.clock() + PHYSICAL_RELEASE_BUDGET_SEC
        try:
            if self.attachment is not None:
                self.attachment.detach(model, deadline=deadline)
            remaining = deadline - self.clock()
            if remaining <= 0:
                raise RuntimeError('PHYSICAL_RELEASE_PRODUCER_DEADLINE')
            report = release_model(model=model, generation=generation, identity=identity,
                sdf=sdf_factory(), probe=probe, delete=delete, create=create,
                timeout=max(0., deadline - self.clock()))
        except Exception as error:
            report = dict(success=False, reason='SIM_RELEASE_ERROR:' + str(error))
        attempt.report = deepcopy(report)
        return report
