"""The simulation session must load with neither physics backend installed."""

import importlib
from pathlib import Path
import pkgutil
import runpy
import sys

import luggage_sim_runtime


def test_driver_and_helpers_load_without_backends(monkeypatch):
    for backend in ('luggage_gazebo', 'luggage_newton'):
        monkeypatch.setitem(sys.modules, backend, None)
    for module in pkgutil.iter_modules(luggage_sim_runtime.__path__):
        importlib.import_module(f'luggage_sim_runtime.{module.name}')
    driver = Path(__file__).parents[1] / 'scripts' / 'joint_operation_sim_driver.py'
    runpy.run_path(str(driver))
