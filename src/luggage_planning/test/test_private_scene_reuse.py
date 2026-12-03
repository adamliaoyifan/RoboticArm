from dataclasses import replace
from moveit_msgs.msg import PlanningScene
from luggage_planning.joint_operation.private_scene_reuse import PrivateSceneReuse
from luggage_planning.placement_prior.snapshot import build_private_snapshot, proposal_scene_hash
from luggage_planning.placement_prior.contracts import Transform
from test_observer_content_identity import snapshot


def test_reuse_matches_rebuild_and_keeps_current_state_and_acquisition():
    cache=PrivateSceneReuse(); scene=PlanningScene()
    options=dict(collision_margin_m=.02,vertical_collision_margin_m=.0,active_cargo_alias=None)
    container=Transform((0.,0.,0.),(0.,0.,0.,1.))
    first=snapshot(occupied=True)
    old=cache.build(first,scene,'model',container,world_hash=proposal_scene_hash(scene),**options)
    scene.robot_state.joint_state.name=['joint1']
    # Joint names are identity, so build once with the new schema.
    scene.robot_state.joint_state.position=[.1]
    cache.build(first,scene,'model',container,world_hash=proposal_scene_hash(scene),**options)
    scene.robot_state.joint_state.position=[.2]
    current=snapshot(occupied=True,observed=3,stamp=20)
    reused=cache.build(current,scene,'model',container,world_hash=proposal_scene_hash(scene),**options)
    rebuilt=build_private_snapshot(current.surface,scene,'model',container,volume=current.volume,**options)
    assert cache.hits==1
    from luggage_planning.joint_operation.search_keys import input_key, snapshot_inputs
    assert input_key('compare',snapshot_inputs(reused))==input_key('compare',snapshot_inputs(rebuilt))
    assert reused.scene_content_hash==rebuilt.scene_content_hash
    assert reused.surface_content_hash==rebuilt.surface_content_hash
    assert old.surface_cdr!=reused.surface_cdr
    changed=snapshot(unknown=True)
    cache.build(changed,scene,'model',container,world_hash=proposal_scene_hash(scene),**options)
    assert cache.hits==1
