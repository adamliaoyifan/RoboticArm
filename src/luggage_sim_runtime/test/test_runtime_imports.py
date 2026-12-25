"""The driver and offline helpers must import without the simulation worker."""

import importlib
from pathlib import Path
import pkgutil
import runpy
import subprocess
import sys


def test_driver_and_helpers_load_without_backends():
    subprocess.run([sys.executable, __file__], check=True, timeout=30)


if __name__ == '__main__':
    sys.modules['luggage_newton'] = None
    sys.modules['mujoco'] = None
    import luggage_sim_runtime

    for module in pkgutil.iter_modules(luggage_sim_runtime.__path__):
        importlib.import_module(f'luggage_sim_runtime.{module.name}')
    driver = Path(__file__).parents[1] / 'scripts' / 'joint_operation_sim_driver.py'
    runpy.run_path(str(driver))
