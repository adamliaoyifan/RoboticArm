"""Select the isolated installed preparation; retain existing frozen replay protocol."""
import sys
from pathlib import Path
root=Path(__file__).resolve().parents[2]
python=root/'install-plan-opt/luggage_planning/local/lib/python3.10/dist-packages'
sys.path.insert(0,str(python))
from luggage_planning.joint_operation.search_session import SearchSession
import luggage_planning.joint_operation.prepare_node as prepare
assert Path(prepare.__file__).resolve().is_relative_to(python)
SearchSession.default_memory_mode='event'
import preparation_backend_replay as driver
driver.production_path=lambda workspace,kind: root/(kind+'-plan-opt')
if __name__=='__main__':driver.main()
