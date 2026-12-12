"""Geometry identity across MoveIt's quaternion normalization at scene loading."""
import numpy as np
from scipy.spatial.transform import Rotation


def pose_equal(left, right):
    def value(pose):
        q=np.asarray([pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w])
        position=np.asarray([pose.position.x,pose.position.y,pose.position.z])
        if not np.isfinite(q).all() or not np.isfinite(position).all() or np.linalg.norm(q)==0.:
            raise ValueError('INVALID_GEOMETRY_POSE')
        return position,Rotation.from_quat(q).as_matrix()
    a,ar=value(left);b,br=value(right)
    return np.allclose(a,b,atol=1e-12,rtol=0.) and np.allclose(ar,br,atol=1e-12,rtol=0.)


def collision_object_equal(left, right):
    if type(left) is not type(right):return False
    pose_arrays={'primitive_poses','mesh_poses','plane_poses','subframe_poses'}
    for field in left.get_fields_and_field_types():
        a,b=getattr(left,field),getattr(right,field)
        if field=='pose':
            if not pose_equal(a,b):return False
        elif field in pose_arrays:
            if len(a)!=len(b) or not all(pose_equal(x,y) for x,y in zip(a,b)):return False
        elif a!=b:return False
    return True


def world_equal(left, right, payload_id):
    objects=lambda scene:{obj.id:obj for obj in scene.world.collision_objects if obj.id!=payload_id}
    a,b=objects(left),objects(right)
    return a.keys()==b.keys() and all(collision_object_equal(a[key],b[key]) for key in a)
