"""Reuse owned production startup/recording/teardown for view-only rehearsal.

The runner's ordinary full-cycle verdict is retained, even if incomplete:
engineering view results are classified independently, never as a box pass.
"""
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(root/'scripts/production'))
import simulation

original = simulation.client_command


def view_command(*args, **kwargs):
    argv = original(*args, **kwargs)
    if kwargs.get('start'):
        return ['/usr/bin/python3', str(Path(__file__).with_name('view_driver03.py')), *argv[4:]]
    return argv


simulation.client_command = view_command
raise SystemExit(simulation.main())
