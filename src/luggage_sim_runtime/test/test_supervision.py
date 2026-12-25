import sys
import time

import pytest

from luggage_sim_runtime.supervision import (
    SessionBudget, failure_cause, run_driver, wait_owned_client,
)


def test_full_budget_and_last_tick():
    budget = SessionBudget.resolve(start=True, preparation_budget_s=1200.,
        execution_budget_s=1200., entry_survey_receipt={'total_budget_s':600.})
    assert budget.driver_s == 3000
    assert budget.total_s >= 180 + 3000 + budget.cleanup_s

    class Pending:
        def poll(self):
            return None

    checked = []
    ticks = iter([1199., 1200., 1201., 2999., 3000., 3001.])
    assert wait_owned_client(Pending(), Pending(), None, None, budget.driver_s,
        clock=lambda: next(ticks), pause=checked.append) == 'client_deadline'
    assert len(checked) == 4
    assert next(ticks) == 3001.


def test_recovery_retries_and_diagnostic_override():
    budget = SessionBudget.resolve(start=True, box_count=2, prepick_replans=1,
        recovery_receipt={'total_recovery_budget_s':12., 'max_extra_view_motions':2})
    assert budget.driver_s == 2*(300+600+300+350+12)
    assert SessionBudget.resolve(start=False, driver_timeout_s=300).driver_s == 180.
    assert SessionBudget.resolve(start=True, driver_timeout_s=700).driver_s == 700.
    with pytest.raises(ValueError):
        SessionBudget.resolve(start=True, preparation_budget_s=float('nan'))


@pytest.mark.parametrize('options', [{}, {'start': True, 'prepick_replans': 2}])
def test_uncapped_budget_uses_independent_wall_time(options):
    budget = SessionBudget.resolve(box_count=None, driver_timeout_s=21600., **options)
    receipt = budget.receipt()
    assert receipt['boxes'] is None
    assert receipt['driver_s'] == receipt['override_s'] == 21600.
    assert receipt['total_s'] == budget.startup_s + 21600. + budget.driver_stop_s + budget.graph_stop_s + budget.cleanup_s
    assert receipt['clock'] == 'monotonic'


@pytest.mark.parametrize('timeout', [None, 0., -1., float('inf'), float('nan'), True, '21600'])
def test_uncapped_budget_requires_finite_positive_driver_timeout(timeout):
    with pytest.raises(ValueError, match='FINITE_POSITIVE_DRIVER_TIMEOUT_REQUIRED'):
        SessionBudget.resolve(start=True, box_count=None, driver_timeout_s=timeout)


def test_uncapped_budget_cannot_also_be_three_box():
    with pytest.raises(ValueError):
        SessionBudget.resolve(start=True, three_box=True, box_count=None, driver_timeout_s=21600.)


@pytest.mark.parametrize('reason,code', [
    ('held payload collision {}', 'HELD_PAYLOAD_COLLISION'),
    ('motion collision {}', 'MOTION_COLLISION'),
    ('operation did not finish in the admitted simulation window', 'SIMULATION_STEP_LIMIT'),
    ('unexpected controller data or disconnect', 'CONTROLLER_DISCONNECTED')])
def test_backend_error_survives_teardown_error(reason, code):
    assert failure_cause(dict(failure={'detail':reason}, outcome='CLOCK_FAILED',
                              teardown_exit_code=2))['code'] == code


def test_no_start_driver_terminated_on_loss(tmp_path):
    class Backend:
        def poll(self):
            return 1
    row = {}
    result = run_driver([sys.executable, '-c', 'import time; time.sleep(40)'],
                        tmp_path/'driver.log', Backend(), row, 10.)
    assert result != 0
    assert row['wait_stop_reason'] == 'launch_exit'
    assert row['exit_code'] is not None
    assert row['elapsed_s'] < 10.


def test_cancel_waits_for_driver_exit(tmp_path):
    class Live:
        def poll(self):
            return None
    def cancel():
        raise KeyboardInterrupt
    row = {}
    with pytest.raises(KeyboardInterrupt):
        run_driver([sys.executable, '-c', 'import time; time.sleep(40)'],
                   tmp_path/'driver.log', Live(), row, 10., on_poll=cancel)
    assert row['wait_stop_reason'] == 'cancelled'
    assert row['exit_code'] is not None
    assert row['begin'] <= row['cancel_monotonic_s'] <= row['terminal_monotonic_s'] <= time.monotonic()
