"""An observer's last bracket has to arrive before the driver advances."""
import pytest

import newton_clock as clock
from test_saturation_prefix import inspect, record_windows
from test_newton_clock import write


@pytest.mark.parametrize('field,value', [
    ('complete', False), ('complete', 1), ('elapsed_wall_s', -1.),
    ('wall_budget_s', 26.), ('wall_budget_s', True), ('finished_monotonic_s', None),
    ('started_monotonic_s', 25.999), ('elapsed_wall_s', 5.),
])
def test_invalid_wait_receipts_never_promote(tmp_path, field, value):
    driver = record_windows(tmp_path/'operation', return_second=26, freeze_second=31)
    facts = clock.read(driver/'manifest.json')
    summary = clock.read(driver/'observer_failure/summary.json')
    wait = dict(complete=True, started_monotonic_s=26., finished_monotonic_s=31.125,
                elapsed_wall_s=5.125, wall_budget_s=25.)
    wait[field] = value
    facts['cycles'][0]['release_wait'] = summary['post_wait'] = wait
    write(driver/'manifest.json', facts)
    write(driver/'observer_failure/summary.json', summary)
    with pytest.raises(ValueError, match='(RELEASE_WAIT|WAIT_TIME)'):
        inspect(driver)


@pytest.mark.parametrize('fault', [
    'late', 'delayed_start', 'missing_recorder', 'missing_driver', 'mismatch',
    'before_last_callback', 'after_terminal', 'prior_cycle', 'clock_reversed'])
def test_wait_matches_return_and_last_bracket(tmp_path, fault):
    driver = record_windows(tmp_path/'operation', return_second=26, freeze_second=51)
    facts = clock.read(driver/'manifest.json')
    summary = clock.read(driver/'observer_failure/summary.json')
    start, end = 26., 51.
    if fault == 'late':
        end += .000001
    elif fault == 'delayed_start':
        start += 1.
    elif fault == 'before_last_callback':
        end = 31.
    elif fault == 'after_terminal':
        facts['stages'][0]['elapsed_s'] += 1.
        start, end = 27., 51.21
    elif fault == 'prior_cycle':
        start, end = 86., 111.
    elif fault == 'clock_reversed':
        end = 25.
    wait = dict(complete=True, started_monotonic_s=start, finished_monotonic_s=end,
                elapsed_wall_s=abs(end-start), wall_budget_s=25.)
    facts['cycles'][0]['release_wait'] = summary['post_wait'] = wait
    if fault == 'missing_recorder':
        del summary['post_wait']
    elif fault == 'missing_driver':
        del facts['cycles'][0]['release_wait']
    elif fault == 'mismatch':
        summary['post_wait'] = dict(wait, finished_monotonic_s=50., elapsed_wall_s=24.)
    write(driver/'manifest.json', facts)
    write(driver/'observer_failure/summary.json', summary)
    with pytest.raises(ValueError, match='RELEASE_WAIT'):
        inspect(driver)


def test_wait_at_exact_deadline_is_complete(tmp_path):
    driver = record_windows(tmp_path/'operation', return_second=26, freeze_second=51)
    facts = clock.read(driver/'manifest.json')
    summary = clock.read(driver/'observer_failure/summary.json')
    wait = dict(complete=True, started_monotonic_s=26., finished_monotonic_s=51.,
                elapsed_wall_s=25., wall_budget_s=25.)
    facts['cycles'][0]['release_wait'] = summary['post_wait'] = wait
    write(driver/'manifest.json', facts)
    write(driver/'observer_failure/summary.json', summary)
    assert len(inspect(driver)['prefix']) == 2
