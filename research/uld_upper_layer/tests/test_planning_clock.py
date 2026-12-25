"""Recorded clock waits retain all observations and the first monitor failure."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from planning_pause import verify_pause_record


class PlanningClock(unittest.TestCase):
    def test_control_response_wait_keeps_monitoring_and_preserves_failure(self):
        record = dict(accepted=True, pause=True)
        samples = [dict(sim_time_s=2.), dict(sim_time_s=2.001)]
        for failure in (None, 'NATIVE_CHECK_FAILED'):
            with self.subTest(failure=failure):
                observed = []

                def observe(row):
                    observed.append(row)
                    if failure:
                        return failure if len(observed) == 1 else 'LATER_FAILURE'

                if failure:
                    with self.assertRaisesRegex(RuntimeError, failure):
                        verify_pause_record(record, samples, observe)
                else:
                    verify_pause_record(record, samples, observe)
                self.assertEqual(observed, samples)
        with self.assertRaisesRegex(RuntimeError, 'PLANNING_CLOCK_CONTROL_REJECTED'):
            verify_pause_record(dict(accepted=False), [], lambda row: None)


if __name__ == '__main__':
    unittest.main()
