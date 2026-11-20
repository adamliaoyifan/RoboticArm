"""Engineering-only stop before Prepare; installed startup motion is unchanged.

Never a product evaluator. The interception prevents every cycle/spawn/attach
request after initial observation, without changing target or motion code.
"""
import importlib.util
import json
from pathlib import Path

from ament_index_python.packages import get_package_prefix


class ViewWiringComplete(BaseException):
    pass


path = Path(get_package_prefix('luggage_gazebo'))/'lib/luggage_gazebo/joint_operation_sim_driver.py'
spec = importlib.util.spec_from_file_location('installed_g9_view_driver', path)
driver = importlib.util.module_from_spec(spec)
spec.loader.exec_module(driver)


def stop_before_prepare(host, **kwargs):
    errors = host.close_captures()
    if errors:
        raise RuntimeError('ENGINEERING_VIEW_CAPTURE_INCOMPLETE:' + ','.join(errors))
    host.record('engineering_view_end.json', json.dumps(dict(
        scope='non-scored initial view and return wiring only',
        completed_boxes=0, prepare_calls=0, cycle_calls=0)).encode())
    host.flush(outcome='ENGINEERING_VIEW_WIRING_PASS', capture_complete=True,
               replay_possible=True, completed_boxes=[], scored_samples=0)
    raise ViewWiringComplete()


driver.run_observed_cycle = stop_before_prepare
try:
    driver.main()
except ViewWiringComplete:
    raise SystemExit(0)
