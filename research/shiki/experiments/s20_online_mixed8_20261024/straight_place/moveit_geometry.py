"""Batch TCP FK for geometry checks; native full CAD checking is unchanged."""
import numpy as np
from scipy.spatial.transform import Rotation

def batch_tcp(runtime,path,native_pose):
 from pick_reference_recorder import PickReferenceRecorder
 if not hasattr(runtime,'_moveit_geometry_fk'):
  runtime._moveit_geometry_fk=PickReferenceRecorder(runtime,runtime.site_urdf)
 recorder=runtime._moveit_geometry_fk
 frames=recorder.transforms(np.asarray(path))
 parent,offset=recorder.offsets[runtime.tcp]
 transforms=frames[parent]@offset
 poses=np.column_stack((transforms[:,:3,3],Rotation.from_matrix(transforms[:,:3,:3]).as_quat()))
 # Validate both ends and interior against the original FK for every segment.
 for index in np.unique(np.linspace(0,len(path)-1,min(5,len(path))).astype(int)):
  expected=native_pose(path[index])[runtime.tcp]
  position=np.linalg.norm(poses[index,:3]-expected[:3])
  angle=(Rotation.from_quat(poses[index,3:]).inv()*Rotation.from_quat(expected[3:])).magnitude()
  if position>1e-5 or angle>1e-5:return None
 return poses
