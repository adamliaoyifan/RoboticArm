"""Fortress built-in fixed-joint actuation; never returns planning geometry.

One DetachableJoint instance belongs to each actual simulated cargo identity.
Detach is acknowledged before the existing physical release replacement.
"""
import json
import subprocess
import time
import threading
import uuid
from pathlib import Path
from luggage_gazebo.attachment_worker import AttachmentWorker
import xml.etree.ElementTree as ET


def dynamic_carry_sdf(text):
    root = ET.fromstring(text)
    root.find('model/static').text = 'false'
    for link in root.findall('model/link'):
        gravity = link.find('gravity')
        if gravity is None:
            gravity = ET.SubElement(link, 'gravity')
        gravity.text = 'false'
    return ET.tostring(root, encoding='unicode')


# The caller waits 15 seconds. Reserve 3 seconds for process/response overhead;
# replacement and native reconciliation share the remaining producer budget.
CARRY_PREPARATION_BUDGET_SEC = 12.0
# SimPhysicalReleaseClient waits 12 seconds; reserve the same overhead margin.
PHYSICAL_RELEASE_BUDGET_SEC = 9.0


class FortressRigidAttachment:
    """Own one physical attempt even when its RPC outcome is unknown.

    reserve() precedes entity replacement. A failed attempt is deliberately
    sticky: a later callback must not replace the child or inject another joint.
    Only a confirmed detach clears the active relation. Attempt directories also
    reject a repeated model after an adapter restart within the same run.
    """

    def __init__(self, world, robot_model, parent_link='elfin_link6', *,
                 evidence_dir, helper=None):
        self.world, self.robot_model, self.parent_link = world, robot_model, parent_link
        self.attached_model = None
        self.pending_model = None
        self._identity = None
        self._submitted = False
        self._lock = threading.Lock()
        if not evidence_dir:
            raise ValueError("ATTACHMENT_EVIDENCE_DIRECTORY_REQUIRED")
        self.evidence_dir = Path(evidence_dir)
        self.evidence_dir.mkdir(parents=True, exist_ok=True)
        if helper is None:
            from ament_index_python.packages import get_package_prefix
            helper = Path(get_package_prefix('luggage_gazebo')) / 'lib/luggage_gazebo/rigid_attachment_probe'
        self.helper = str(helper)
        self._worker = AttachmentWorker(self.helper, self.evidence_dir)

    def close(self):
        self._worker.close()

    def reserve(self, model):
        with self._lock:
            if self.pending_model is not None or self.attached_model is not None:
                raise RuntimeError('RIGID_ATTACHMENT_ALREADY_OWNED')
            if not model or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in model):
                raise ValueError('INVALID_ENTITY_NAME')
            self.pending_model = model  # Sticky even if durable reservation fails.
            attempt = self.evidence_dir / model
            # Exclusive creation is a durable single-injection fence, not proof
            # that a previous attempt failed to execute.
            attempt.mkdir()
            self._attempt = attempt
            (attempt / 'reservation.json').write_text(json.dumps({
                'model': model, 'world': self.world, 'robot_model': self.robot_model,
                'parent_link': self.parent_link, 'attempt_id': uuid.uuid4().hex,
                'monotonic_ns': time.monotonic_ns(), 'wall_time_ns': time.time_ns()}))

    def blocks_replacement(self, model):
        """Unresolved ownership also survives adapter/process reconstruction."""
        attempt = self.evidence_dir / model if model else None
        return self.pending_model is not None or self.attached_model is not None or bool(
            attempt and attempt.exists() and not (attempt/'released.json').exists())

    def require_replaceable(self, model):
        """One guard for clear, finalize and restoring collision masks."""
        if self.blocks_replacement(model):
            raise RuntimeError('RIGID_ATTACHMENT_ALREADY_OWNED')

    def record_replacement(self, report):
        (self._attempt/'replacement.json').write_text(json.dumps(report, indent=2))

    def _invoke(self, action, model, deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError('RIGID_PRODUCER_DEADLINE')
        directory = self._attempt / action
        directory.mkdir()  # A second invocation is never a transport retry.
        command = [self.helper, action, self.world, self.robot_model,
                   self.parent_link, model, str(remaining), str(directory)]
        if action == 'detach':
            command.extend(self._identity)
        record = {'command': command, 'started_monotonic_ns': time.monotonic_ns(),
                  'stdout': '', 'stderr': '', 'returncode': None}
        try:
            result = self._worker.run(command, timeout=remaining + .25)
            record.update(stdout=result.stdout, stderr=result.stderr,
                          returncode=result.returncode)
        except subprocess.TimeoutExpired as error:
            def as_text(value):
                return value.decode(errors='replace') if isinstance(value, bytes) else value or ''
            record.update(stdout=as_text(error.stdout), stderr=as_text(error.stderr),
                          transport_error='helper_deadline')
        except OSError as error:
            record['transport_error'] = str(error)
        finally:
            record['worker_pid'] = self._worker.process.pid if self._worker.process else None
            record['worker_stderr'] = str(self._worker.log_path)
            record['finished_monotonic_ns'] = time.monotonic_ns()
            (directory / 'process.json').write_text(json.dumps(record, indent=2))
        try:
            verdict = json.loads(record['stdout'])
        except (ValueError, TypeError):
            verdict = {}
        if (record['returncode'] != 0 or verdict.get('success') is not True
                or time.monotonic() >= deadline):
            raise RuntimeError('RIGID_' + action.upper() + '_UNCONFIRMED:' +
                               str(verdict.get('reason', record.get('transport_error', record['stderr']))) +
                               ':evidence=' + str(directory))
        return verdict

    def attach(self, model, *, deadline=None):
        with self._lock:
            if self.pending_model != model or self._submitted:
                raise RuntimeError('RIGID_ATTACHMENT_NOT_RESERVED_OR_ALREADY_SUBMITTED')
            self._submitted = True  # Never clear on timeout/exception.
            verdict = self._invoke('attach', model,
                deadline if deadline is not None else time.monotonic()+CARRY_PREPARATION_BUDGET_SEC)
            self._identity = tuple(str(verdict[key]) for key in (
                'parent_model_id', 'parent_link_id', 'child_model_id', 'child_link_id'))
            self.attached_model = model

    def detach(self, model, *, deadline=None):
        with self._lock:
            if self.attached_model != model:
                raise RuntimeError('RIGID_RELEASE_IDENTITY_MISMATCH')
            self._invoke('detach', model,
                deadline if deadline is not None else time.monotonic()+PHYSICAL_RELEASE_BUDGET_SEC)
            (self._attempt/"released.json").write_text(json.dumps({"identity": self._identity}))
            self.attached_model = None
            self.pending_model = None
            self._identity = None
            self._submitted = False
