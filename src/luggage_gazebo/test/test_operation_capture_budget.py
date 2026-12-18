"""A declared multi-box capture retains old inputs and refuses a full archive."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest


def test_driver_append_budget_refuses_before_partial_file(tmp_path):
    path=Path(__file__).parents[2]/'luggage_sim_runtime/scripts/joint_operation_sim_driver.py'
    spec=importlib.util.spec_from_file_location('capture_budget_driver',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    owner=SimpleNamespace(folder=tmp_path,records=[],_record_bytes=0,
                          record_limit_bytes=10,flush=lambda:None)
    module.OperationSimDriver._record_locked(owner,'first',b'123456')
    first=(tmp_path/'0000_first.cdr').read_bytes()
    module.OperationSimDriver._record_locked(owner,'second',b'7890')
    with pytest.raises(RuntimeError,match='DRIVER_CAPTURE_LIMIT'):
        module.OperationSimDriver._record_locked(owner,'third',b'x')
    assert (tmp_path/'0000_first.cdr').read_bytes()==first
    assert len(owner.records)==2 and owner._record_bytes==10
    assert not (tmp_path/'0002_third.cdr').exists()
