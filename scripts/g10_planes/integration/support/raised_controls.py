"""Remove one voxel from a real controlled view and rerun the affected decision."""
from dataclasses import asdict, replace
from time import monotonic

import numpy as np
import yaml
from rclpy.serialization import deserialize_message

from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.joint_operation.place_targets import placement_waypoints

from .audit_held import raw
from .held_maps import PREFIX
from .held_scene import WORLD
from .held_trial import save
from .observed_release import _columns
from .raised_case import bind_case, compare_paths, map_case, measured_query


def with_unknown(directory, snapshot, xyz):
    config = ObserverConfiguration.load(directory/'geometry.yaml', directory/'observer.yaml')
    identity = yaml.safe_load((directory/'0/observer-reply.yaml').read_bytes())['after']
    shape = config.dimensions_xyz[::-1]
    v = snapshot.volume
    states, sources = (np.frombuffer(data, 'u1').reshape(shape).copy()
                       for data in (v.states, v.evidence_sources))
    index = xyz[::-1]
    if states[index] != 1:
        raise ValueError('CONTROL_REQUIRES_KNOWN_FREE')
    states[index] = sources[index] = 0
    columns = _columns(directory/'0/columns.csv')
    known = np.count_nonzero((states == 1) | (states == 2), axis=0)
    for c in columns:
        c['known_count'] = int(known[c['y'], c['x']])
    return assemble_snapshot(config, identity, snapshot.source.validity_generation, columns,
        states.tobytes(), evidence_sources=sources.tobytes(),
        scene_revision=snapshot.source.scene_revision, request_id=snapshot.surface.record()['request_id'])


def check_unknown(native, base, snapshot, heights, pads, route):
    directory = native.stack.directory
    target = route.target
    _, _, _, entry, retreat = placement_waypoints(WORLD, target, base.tcp_from_box.inverse(),
                                                  measured_height=base.wdh[2])
    # At the centre of the seam, across guard, body, release and gripper path.
    # At (40,20) the top of A is observed but the next cell below is unseen.
    v = snapshot.volume
    assert np.frombuffer(v.states, dtype="u1").reshape(v.dimensions_xyz[::-1])[11,20,40] == 0
    def tool_layer(pose, offset):
        return int((pose.translation[2]-WORLD.translation[2]+offset)/v.resolution_m)
    tests = [('below', 8, None), ('guard', 12, None), ('body', 18, None), ('release', 27, None),
             ('tool', tool_layer(entry, .031), 1), ('withdraw', tool_layer(retreat, .31), 2)]
    results = {}
    for label, z, leg_index in tests:
        folder = directory/('unknown-'+label)
        folder.mkdir()
        xyz = (40, 24, z)
        current = with_unknown(directory/'carryon-input', snapshot, xyz)
        evidence = replace(heights, source=current.source)
        bound = bind_case(base, current)
        query = measured_query(bound, current, evidence, pads, label)
        context = dict(owner=query.owner, task=label, case=bound, snapshot=current, heights=evidence)
        detail, hot = compare_paths(query, target, context, folder)
        item = dict(xyz=xyz, before=asdict(snapshot.source), after=asdict(current.source),
                    hot_s=hot, eligible=detail['eligible'], reasons=detail['reasons'], native=detail['native']['reason'])
        results[label] = item
        if label == 'below':
            mapped, _ = map_case(current, bound, target, query.owner, folder)
            phases = mapped.scenes(WORLD.compose(target))
            scenes = (phases.carry, phases.carry, phases.retreat)
            checks = native.certify_bundle(scenes, route.legs,
                input_key('below', phases.carry.identity, phases.retreat.identity, route.legs),
                monotonic()+2.)
            item.update(checks=[asdict(proof) for proof in checks])
        if leg_index is not None:
            mapped, _ = map_case(current, bound, target, query.owner, folder)
            phases = mapped.scenes(WORLD.compose(target))
            scene = phases.carry if leg_index == 1 else phases.retreat
            leg = route.legs[leg_index]
            proof, = native.certify_bundle((scene,), (leg,),
                input_key('control', label, scene.identity, leg), monotonic()+2.)
            wire = native.stack.records[-1]
            reply = deserialize_message(raw(directory, wire), ValidateRouteV2.Response)
            result, = reply.leg_results
            item.update(certificate=asdict(proof), record=wire, reason=result.reason,
                        sample=result.first_invalid_sample, contact=result.detail)
        save(directory/'unknown.json', results)
    for label, item in results.items():
        assert max(item['hot_s']) <= .25
        if label in ('tool', 'withdraw'):
            assert item['eligible'] and not item['certificate']['accepted'], item
            assert item['reason'] == 'COLLISION' and PREFIX in item['contact'], item
            assert base.name not in item['contact'] and item['sample'] > 0
        elif label == 'below':
            assert len(item['checks']) >= 3 and all(p['accepted'] for p in item['checks'])
            assert item['eligible'] and item['native'] == 'unknown_above_floor', item
        else:
            assert not item['eligible'] and item['reasons'], item
