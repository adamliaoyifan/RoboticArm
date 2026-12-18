"""Admit a runner-owned controller-probe receipt before starting a cargo job.

This does not authorize motion or replace active-controller/sensor/scene checks.
Only the explicit-start caller supplies an operation callback. The evidence
folder must be fresh and owned by that caller's current launch; the receipt's
run_scope must name this launch's evidence root, so a receipt left by another
round cannot admit this one.
"""
import time
from pathlib import Path

from luggage_sim_runtime.controller_probe import read_probe_receipt


def run_after_controller_probe(folder,launch,*,deadline,on_ready,on_admission=None,
                               clock=time.monotonic,sleep=time.sleep):
    """Wait under the caller's deadline; call on_ready exactly once on admission.

    Returns (work_exit_code, admission). A failed/terminal launch, bad receipt or
    deadline invokes no operation. on_admission records the result BEFORE any
    operation callback so a later interrupted job retains the startup decision.
    """
    folder=Path(folder)
    started=clock()
    while True:
        if launch.poll() is not None:
            admission=dict(ok=False,reason='STARTUP_LAUNCH_TERMINAL')
            break
        if clock()>=deadline:
            admission=dict(ok=False,reason='STARTUP_CONTROLLER_PROBE_DEADLINE')
            break
        admission=read_probe_receipt(folder,run_scope=folder.parents[1])
        if admission is not None:break
        sleep(min(.05,max(0.,deadline-clock())))
    if admission['ok'] and (clock()>=deadline or launch.poll() is not None):
        admission=dict(ok=False,reason='STARTUP_REVOKED_BEFORE_DISPATCH')
    admission['elapsed_s']=clock()-started
    if on_admission:on_admission(admission)
    return (on_ready() if admission['ok'] else 1),admission
