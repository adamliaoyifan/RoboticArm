"""Exercise engineering stop through actual installed flush without ROS node."""
import ast, importlib.util, json, tempfile, threading, types
from pathlib import Path
from ament_index_python.packages import get_package_prefix
root=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('driver', Path(get_package_prefix('luggage_gazebo'))/'lib/luggage_gazebo/joint_operation_sim_driver.py')
driver=importlib.util.module_from_spec(spec);spec.loader.exec_module(driver)
source=ast.parse((root/'view_driver03.py').read_text())
items=[x for x in source.body if isinstance(x,(ast.ClassDef,ast.FunctionDef))]
namespace={'json':json};exec(compile(ast.Module(body=items,type_ignores=[]),'view_driver03.py','exec'),namespace)
with tempfile.TemporaryDirectory() as tmp:
 host=types.SimpleNamespace(folder=Path(tmp),_record_lock=threading.RLock(),records=[],stages=[],completed_boxes=[],close_captures=lambda:[],record=lambda *a:None)
 host.flush=types.MethodType(driver.OperationSimDriver.flush,host)
 try: namespace['stop_before_prepare'](host)
 except namespace['ViewWiringComplete']: pass
 else: raise AssertionError('missing stop sentinel')
 x=json.loads((host.folder/'manifest.json').read_text());assert x['outcome']=='ENGINEERING_VIEW_WIRING_PASS' and x['completed_boxes']==[] and x['scored_samples']==0
 host.flush();assert json.loads((host.folder/'manifest.json').read_text())==x
print(json.dumps({'passed':True,'actual_installed_flush':True,'late_flush_preserves_result':True,'sim_nodes':0}))
