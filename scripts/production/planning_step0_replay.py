"""Select the isolated installed preparation; retain existing frozen replay protocol."""
import sys
import os
from pathlib import Path
root=Path(__file__).resolve().parents[2]
variant = os.environ.get('ELFIN_PLANNING_INSTALL', 'install-plan-opt')
if variant not in ('install-plan-opt', 'install-plan-opt-base', 'install-plan-opt-t1'):
    raise ValueError('ISOLATED_PLANNING_INSTALL_REQUIRED')
python=root/variant/'luggage_planning/local/lib/python3.10/dist-packages'
sys.path.insert(0,str(python))
from luggage_planning.joint_operation.search_session import SearchSession
import luggage_planning.joint_operation.prepare_node as prepare
assert Path(prepare.__file__).resolve().is_relative_to(python)
SearchSession.default_memory_mode='event'
import preparation_backend_replay as driver
driver.production_path=lambda workspace,kind: root/(variant if kind == 'install' else kind+'-plan-opt')
if __name__=='__main__':driver.main()
