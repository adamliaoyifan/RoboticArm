from dataclasses import asdict, dataclass
import math
import os
import re
import signal
import subprocess
import time


@dataclass(frozen=True)
class SessionBudget:
    startup_s: float = 180.
    survey_s: float = 0.
    prepare_s: float = 0.
    execute_s: float = 0.
    retries_s: float = 0.
    recovery_s: float = 0.
    boxes: int | None = 0
    override_s: float | None = None
    driver_stop_s: float = 20.
    graph_stop_s: float = 60.
    cleanup_s: float = 50.

    @classmethod
    def resolve(cls, *, start=False, three_box=False, prepick_replans=0, recovery_receipt=None,
                box_count=1, driver_timeout_s=None, entry_survey_receipt=None,
                preparation_budget_s=300., execution_budget_s=600.):
        if box_count is None and three_box:
            raise ValueError('CONFLICTING_BOX_WORKLOADS')
        if (box_count is None or driver_timeout_s is not None) and (
                type(driver_timeout_s) not in (int, float)
                or not math.isfinite(driver_timeout_s) or driver_timeout_s <= 0):
            raise ValueError('FINITE_POSITIVE_DRIVER_TIMEOUT_REQUIRED')
        if not start and box_count is not None:
            return cls()
        recovery = (recovery_receipt['total_recovery_budget_s'] if recovery_receipt and
                    recovery_receipt['max_extra_view_motions'] > 0 else 0.)
        survey = entry_survey_receipt['total_budget_s'] if entry_survey_receipt else 0.
        if (any(not math.isfinite(v) or v <= 0 for v in (preparation_budget_s, execution_budget_s))
                or any(not math.isfinite(v) or v < 0 for v in (survey, recovery))
                or (box_count is not None and box_count < 1) or prepick_replans < 0):
            raise ValueError('FINITE_POSITIVE_OPERATION_BUDGETS_REQUIRED')
        return cls(survey_s=survey, prepare_s=preparation_budget_s, execute_s=execution_budget_s,
                   retries_s=(preparation_budget_s + 350.) * prepick_replans, recovery_s=recovery,
                   boxes=3 if three_box else box_count, override_s=driver_timeout_s)

    @property
    def driver_s(self):
        if self.boxes == 0:
            return self.startup_s
        if self.override_s is not None:
            return self.override_s
        if self.boxes is None:
            raise ValueError('FINITE_POSITIVE_DRIVER_TIMEOUT_REQUIRED')
        per_box = self.prepare_s + self.execute_s + self.retries_s + self.recovery_s
        return self.survey_s + self.boxes * per_box

    @property
    def total_s(self):
        return (self.startup_s + (self.driver_s if self.boxes != 0 else 0.)
                + self.driver_stop_s + self.graph_stop_s + self.cleanup_s)

    def receipt(self):
        return dict(asdict(self), driver_s=self.driver_s, total_s=self.total_s, clock='monotonic')


def client_timeout_s(**options):
    return SessionBudget.resolve(**options).driver_s


def wait_owned_client(client, launch, metrics, physics, deadline, *, on_poll=None,
                      clock=time.monotonic, pause=time.sleep):
    while True:
        if on_poll is not None:
            on_poll()
        if client.poll() is not None:
            return 'client_exit'
        if launch.poll() is not None:
            return 'launch_exit'
        remaining = deadline - clock()
        if remaining <= 0:
            return 'client_deadline'
        if metrics is not None and metrics.poll() is not None:
            return 'runtime_metrics_exit'
        if physics is not None and physics.poll() is not None:
            return 'reference_exit'
        pause(min(.1, remaining))


def stop_driver(client, row):
    if client.poll() is None:
        row['cancel_monotonic_s'] = time.monotonic()
        for sig, seconds in ((signal.SIGINT, 15.), (signal.SIGTERM, 5.), (signal.SIGKILL, 1.)):
            try:
                os.killpg(client.pid, sig)
            except ProcessLookupError:
                break
            try:
                client.wait(timeout=seconds)
                break
            except subprocess.TimeoutExpired:
                row['stop_timeout'] = sig.name
    terminal = time.monotonic()
    row.update(exit_code=client.poll(), terminal_monotonic_s=terminal, elapsed_s=terminal-row['begin'],
               remaining_s=row['deadline_monotonic_s']-terminal)


def run_driver(command, log, backend, row, budget_s, *, env=None, metrics=None,
               physics=None, on_poll=None, deadline=None, record=None):
    began = time.monotonic()
    deadline = min(began+budget_s, deadline) if deadline is not None else began+budget_s
    row.update(begin=began, command=command, wall_budget_s=budget_s, deadline_monotonic_s=deadline)
    if began >= deadline:
        row['wait_stop_reason'] = 'client_deadline'
        raise TimeoutError('DRIVER_DEADLINE_BEFORE_START')
    with log.open('x') as stream:
        client = subprocess.Popen(command, env=env, stdout=stream, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        try:
            row['pid'] = client.pid
            if record:
                record()
            row['wait_stop_reason'] = wait_owned_client(client, backend, metrics, physics, deadline,
                                                        on_poll=on_poll)
        except KeyboardInterrupt:
            row['wait_stop_reason'] = 'cancelled'
            raise
        except Exception:
            row['wait_stop_reason'] = 'monitor_failure'
            raise
        finally:
            stop_driver(client, row)
            if record:
                record()
    return client.returncode if row['wait_stop_reason'] == 'client_exit' else 1


def failure_cause(manifest):
    failure = manifest.get('failure') or {}
    reason = failure.get('detail', '') if isinstance(failure, dict) else str(failure)
    first = manifest.get('first_failure')
    if first and isinstance(failure, dict) and first.get('monotonic_s', math.inf) < failure.get('monotonic_s', 0.):
        return first
    for prefix, code in (
        ('held payload collision', 'HELD_PAYLOAD_COLLISION'),
        ('motion collision', 'MOTION_COLLISION'),
        ('controller disconnected', 'CONTROLLER_DISCONNECTED'),
        ('camera stopped', 'CAMERA_DISCONNECTED'),
        ('lidar stopped', 'LIDAR_DISCONNECTED'),
        ('unexpected controller data or disconnect', 'CONTROLLER_DISCONNECTED'),
        ('operation did not finish in the admitted simulation window', 'SIMULATION_STEP_LIMIT'),
        ('worker disconnected or clock ownership lost', 'WORKER_OR_CLOCK_LOST'),
        ('clock ownership lost', 'CLOCK_LOST'),
    ):
        if reason.startswith(prefix):
            return dict(stage='backend', code=code, detail=reason)
    if manifest.get('first_failure'):
        return manifest['first_failure']
    if reason:
        return dict(stage='backend', code='BACKEND_FAILED', detail=reason)
    if manifest.get('teardown_exit_code') or manifest.get('residuals_after'):
        return dict(stage='cleanup', code='TEARDOWN_INCOMPLETE')


def driver_facts(manifest, exit_code, *, start):
    """Classify one finished driver run from its own manifest only."""
    outcome = manifest.get('outcome')
    complete = bool(manifest.get('capture_complete'))
    classification = manifest.get('stop_classification')
    if exit_code == 0 and manifest.get('until_saturation'):
        status = 'INCOMPLETE'
    elif exit_code == 0 and complete and not start and outcome == 'READY_ONLY':
        status = 'STARTUP_READY'
    elif (exit_code == 0 and complete and start and outcome == 'FULL_CYCLE_PASS'
          and len(manifest.get('completed_boxes') or []) == 1):
        from luggage_perception.declared_size import INPUT_SOURCE
        status = ('DRIVER_COMPLETED_DECLARED_SIZE' if manifest.get('size_source') == INPUT_SOURCE
                   else 'DRIVER_COMPLETED')
    elif (exit_code == 0 and complete and start
          and outcome in ('TWO_BOX_PASS', 'BOX_LIMIT_REACHED')
          and len(manifest.get('completed_boxes') or []) > 1):
        status = 'DRIVER_COMPLETED'
    elif (start and complete and exit_code == 1 and outcome == 'INCOMPLETE'
          and str(manifest.get('reason', '')).startswith('RuntimeError:PREPARE:CPP_DECISION_REFUSED:')
          and not manifest.get('completed_boxes')
          and not any(re.search(r'_execute(_retry_\d+)?_goal\.cdr$', r['file']) for r in manifest.get('records', []))):
        status = 'NATIVE_REFUSAL'
    else:
        status = 'INCOMPLETE'
    return dict(status=status, outcome=outcome, stop_classification=classification,
                capture_complete=complete, exit_code=exit_code, reason=manifest.get('reason', ''))
