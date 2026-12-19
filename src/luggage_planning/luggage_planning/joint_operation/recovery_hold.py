"""One fixed qualification window for the measured, continuously sealed grasp."""
from dataclasses import dataclass
import math
import time

from luggage_planning.attachment.vacuum_backend import MAX_AGE_NS, SEALED, VacuumReading
from luggage_planning.planning_contract.stationary_attachment import StationaryAttachmentEvidence


MAX_RECOVERY_S = 60.


@dataclass(frozen=True)
class PhysicalHold:
    failed_plan_digest: str
    evidence: StationaryAttachmentEvidence
    record_digest: str
    controller_session: str
    seal: VacuumReading
    expires_ns: int
    deadline: float

    @classmethod
    def freeze(cls, plan, actual, controller_session, reading, now_ns, limit_s):
        # Qualification and recording may have consumed part of the hold.
        # Neither receipt time nor the recovery request can restart this clock.
        began = time.monotonic()
        e = actual.evidence
        if (not 0 < limit_s <= MAX_RECOVERY_S or not controller_session
                or reading.source_instance != controller_session
                or not reading.confirmed(SEALED, 0)
                or not 0 < reading.run_start_ns <= reading.stamp_ns <= now_ns
                or reading.run_start_ns > e.tcp_confirmation_stamp_ns
                or now_ns - reading.stamp_ns > MAX_AGE_NS
                or not 0 < e.box_acquisition_stamp_ns <= e.tcp_confirmation_stamp_ns <= now_ns
                or (e.request_id, e.box_id, e.generation, e.scene_revision, e.box_acquisition_stamp_ns)
                != (plan.identity.request_id, plan.identity.box_id, plan.identity.generation,
                    plan.identity.scene_revision, plan.identity.observation_stamp_ns)
                or e.geometry_sha256 != actual.geometry.digest()
                or actual.record.evidence_digest != e.digest()):
            raise ValueError('RECOVERY_PHYSICAL_HOLD_UNQUALIFIED')
        expires = min(e.tcp_confirmation_stamp_ns, reading.run_start_ns) + int(limit_s * 1e9)
        if now_ns >= expires:
            raise ValueError('RECOVERY_PHYSICAL_HOLD_EXPIRED')
        return cls(plan.plan_digest, e, actual.record.digest(), controller_session, reading,
                   expires, began + (expires - now_ns) / 1e9)

    def window(self, began, budget_s, now_ns):
        if not math.isfinite(budget_s) or budget_s <= 0:
            raise ValueError('RECOVERY_BUDGET_INVALID')
        now = time.monotonic()
        end = min(began + min(MAX_RECOVERY_S, budget_s), self.deadline,
                  now + (self.expires_ns - now_ns) / 1e9)
        if now >= end or now_ns < self.seal.stamp_ns:
            raise ValueError('RECOVERY_WINDOW_EXPIRED')
        return end

    def require_current(self, base, reading, now_ns):
        if (now_ns >= self.expires_ns or now_ns < self.seal.stamp_ns
                or time.monotonic() >= self.deadline):
            raise ValueError('RECOVERY_PHYSICAL_HOLD_EXPIRED')
        if (base.released or base.actual is None or base.provider is None or base.geometry is None
                or base.plan.plan_digest != self.failed_plan_digest
                or base.actual.evidence != self.evidence or base.actual.record.digest() != self.record_digest
                or base.geometry.digest() != self.evidence.geometry_sha256
                or not base.provider.retains_stationary_attachment(base.actual.record, self.evidence)):
            raise ValueError('RECOVERY_MEASURED_ATTACHMENT_UNAVAILABLE')
        if (reading.bits != SEALED or reading.source_instance != self.controller_session
                or not 0 <= now_ns - reading.stamp_ns <= MAX_AGE_NS
                or reading.sequence < self.seal.sequence or reading.epoch != self.seal.epoch
                or reading.run_start_ns != self.seal.run_start_ns):
            raise ValueError('RECOVERY_SEAL_INTERRUPTED')
        return base.geometry
