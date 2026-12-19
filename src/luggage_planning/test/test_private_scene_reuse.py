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


def test_study_cache_pins_height_policy_and_observation():
    import json
    import pytest
    from dataclasses import asdict

    cache = PrivateSceneReuse()
    scene = PlanningScene()
    current = snapshot(occupied=True)
    container = Transform((0., 0., 0.), (0., 0., 0., 1.))

    def build(frame, height, pose=container):
        return cache.build(frame, scene, 'model', pose, world_hash=proposal_scene_hash(scene),
            collision_margin_m=.02, vertical_collision_margin_m=0., active_cargo_alias=None,
            envelope_height_m=height)

    first = build(current, .1)
    assert build(current, .1).scene_content_hash == first.scene_content_hash
    assert cache.hits == 1
    build(current, .2)
    build(current, None)
    build(current, .2)
    build(current, .2, replace(container, translation=(.1, 0., 0.)))
    build(current, .2)
    source = replace(current.source, epoch='2')
    confirmation = json.loads(current.surface.confirmation_json)
    confirmation['observer_source'] = asdict(source)
    changed = replace(current, source=source, volume=replace(current.volume, source=source),
        surface=replace(current.surface, confirmation_json=json.dumps(confirmation).encode()))
    build(changed, .2)
    build(snapshot(occupied=True, observed=5), .2)
    build(current, 1.)
    with pytest.raises(ValueError):
        build(current, True)
    with pytest.raises(ValueError):
        build(replace(current, source=source), 1.)
    assert cache.hits == 1
