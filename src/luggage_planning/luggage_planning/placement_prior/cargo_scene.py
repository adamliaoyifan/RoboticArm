"""Bind O's immutable cargo versions to exact MoveIt boxes, without inflation."""
import json
from luggage_description.payload_geometry.phase_geometry import PlacedGeometry
from luggage_planning.placement_prior.contracts import Transform

AUTHORITY_DB = 'elfin:phase-geometry:v1'


def collision_object(authority, *, alias=None):
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive
    if authority.frame_id != 'world':
        raise ValueError('WORLD_CARGO_AUTHORITY_REQUIRED')
    result = CollisionObject(id=alias or authority.geometry.object_id, operation=CollisionObject.ADD)
    result.header.frame_id = 'world'
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = authority.collision_pose[0]
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = authority.collision_pose[1]
    result.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,
        dimensions=list(authority.geometry.collision_dimensions_wdh))]
    result.primitive_poses = [pose]
    result.type.db = AUTHORITY_DB
    result.type.key = json.dumps(authority.record(), sort_keys=True, separators=(',', ':'), allow_nan=False)
    return result


def validate_object(obj, authority, *, alias=None):
    if (obj.id != (alias or authority.geometry.object_id) or len(obj.primitives) != 1
            or obj.primitives[0].type != obj.primitives[0].BOX or len(obj.primitive_poses) != 1
            or obj.meshes or obj.mesh_poses or obj.planes or obj.plane_poses):
        raise ValueError('CARGO_SCENE_SHAPE_AUTHORITY_MISMATCH')
    def transform(pose, legacy=False):
        p = (pose.position.x, pose.position.y, pose.position.z)
        q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        if legacy and p == (0.,0.,0.) and q == (0.,0.,0.,0.):
            q = (0.,0.,0.,1.)
        return Transform(p,q)
    actual = transform(obj.pose, True).compose(transform(obj.primitive_poses[0]))
    authority.assert_collision_box(dimensions=obj.primitives[0].dimensions,
        translation=actual.translation, quaternion=actual.quaternion_xyzw, frame_id=obj.header.frame_id)
    if obj.type.db == AUTHORITY_DB:
        recorded = PlacedGeometry.from_record(json.loads(obj.type.key))
        if recorded.geometry.digest() != authority.geometry.digest():
            raise ValueError('CARGO_SCENE_VERSION_MISMATCH')
        recorded.assert_collision_box(dimensions=authority.geometry.collision_dimensions_wdh,
            translation=authority.collision_pose[0], quaternion=authority.collision_pose[1], frame_id='world')


def compose_cargo(scene, volume, world_from_container, *, active_alias=None):
    """Return source objects once; only the currently owned release can alias.

    A pending release blocks another preparation. The active execution still
    names its payload by the existing pickup ID for its scoped contact policy.
    Every other object requires matching published MoveIt geometry/version.
    """
    records = getattr(volume, 'cargo_geometry_json', ())
    by_id = {obj.id:obj for obj in scene.world.collision_objects}
    if len(by_id) != len(scene.world.collision_objects):
        raise ValueError('DUPLICATE_WORLD_OBJECT_ID')
    if not records:
        if any(obj.type.db == AUTHORITY_DB for obj in scene.world.collision_objects):
            raise ValueError('CARGO_SCENE_WITHOUT_MAP_AUTHORITY')
        return False
    authorities = [PlacedGeometry.from_record(json.loads(row)).transformed('world',
        world_from_container.translation, world_from_container.quaternion_xyzw) for row in records]
    if len({a.geometry.object_id for a in authorities}) != len(authorities):
        raise ValueError('DUPLICATE_CARGO_AUTHORITY')
    expected_ids = set()
    for authority in authorities:
        identifier = authority.geometry.object_id
        active = active_alias is not None and active_alias[0] == identifier
        alias = active_alias[1] if active else identifier
        if alias in expected_ids:
            raise ValueError('DUPLICATE_CARGO_ALIAS')
        if authority.geometry.phase == 'release_pending' and not active:
            raise ValueError('CARGO_RELEASE_TRANSITION_PENDING')
        if authority.geometry.phase not in ('release_pending', 'placed_retained', 'settled'):
            raise ValueError('CARGO_STATIC_PHASE_REQUIRED')
        if alias not in by_id:
            raise ValueError('CARGO_MAP_SCENE_PUBLICATION_INCOMPLETE')
        if not active and by_id[alias].type.db != AUTHORITY_DB:
            raise ValueError('CARGO_SCENE_VERSION_REQUIRED')
        validate_object(by_id[alias], authority, alias=alias)
        by_id[alias] = collision_object(authority, alias=alias)
        expected_ids.add(alias)
    if any(obj.type.db == AUTHORITY_DB and obj.id not in expected_ids for obj in by_id.values()):
        raise ValueError('CARGO_SCENE_VERSION_NOT_IN_SNAPSHOT')
    scene.world.collision_objects = list(by_id.values())
    return True
