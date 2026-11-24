import sys,runpy
from pathlib import Path
root=Path('/home/adamliao/.cache/elfin-g12-atlas-binding')
for name in ('luggage_description','luggage_planning'):
    sys.path.insert(0,str(root/'src'/name))
sys.argv=['atlas_qualification','--atlas-dir',str(root/'src/luggage_planning/data/reachability_atlas_deploy_update_gazebo'),'--scene-file',str(root/'src/luggage_description/config/scene_tf_deploy_update.yaml'),'--resource-prefix','/home/adamliao/work/elfin_humble_ws/install-production','--validation-id','g12-atlas-binding-reviewed-source-347f0f9b','--output',str(root/'src/luggage_planning/data/reachability_atlas_deploy_update_gazebo/operation_atlas_qualification_v2.json')]
runpy.run_module('luggage_planning.joint_operation.atlas_qualification',run_name='__main__')
