#!/usr/bin/env python3
"""Reclassify sealed generation7 rays; no new pose, motion or sensor facts."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path('src/luggage_gazebo').resolve()))
from luggage_gazebo.startup_visibility import through_aperture
from luggage_description.scene_tf_config_utils import (
    load_scene_tf_config, world_transform, container_opening_axes_in_container,
    container_opening_aperture_corners_in_container)

ROOT = Path(__file__).resolve().parent
PREVIOUS = ROOT.parent/'balanced_view_followup'
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    paths = [PREVIOUS/'camera_origins.json', PREVIOUS/'coupled_views.json',
             PREVIOUS/'domains.json', PREVIOUS/'native_freeze.json',
             ROOT.parent/'preview_map_followup/preview_gain.json', RUN/'runtime/launch.json',
             Path('src/luggage_gazebo/luggage_gazebo/startup_visibility.py')]
    matrix, views, domains, native, preview, launch = [json.loads(p.read_text()) for p in paths[:-1]]
    assert sha(paths[0]) == native['sha256']
    assert sha(paths[1]) == native['coupled_sha256']
    scene_path = Path(launch['resolved']['scene_tf_config'])
    contract_path = RUN.parent.parent/'evaluator_contract.json'
    contract = json.loads(contract_path.read_text())
    assert sha(scene_path) == contract['frozen_files'][str(scene_path)]
    config = load_scene_tf_config(scene_path)
    translation, rpy = world_transform(config, 'container_link')
    rotation = Rotation.from_euler('xyz', rpy)
    corners = rotation.apply(container_opening_aperture_corners_in_container(config))+translation
    axes = rotation.apply(container_opening_axes_in_container(config))
    assert np.allclose(corners, matrix['aperture_corners_world'], atol=1e-12, rtol=0)
    result = dict(inputs={str(p):sha(p) for p in paths+[scene_path, contract_path]},
                  aperture_corners_world=corners.tolist(), aperture_axes_world=axes.tolist(),
                  cells=[], complete=False, new_poses=0, refinements=0, native_calls=0,
                  actions=0, map_writes=0, physical_visibility='not_evaluated')
    for cell in views['cells']:
        row = dict(case=cell['case'], sensors={}, domains={})
        for sensor, data in cell['sensors'].items():
            masks = {}
            for name, targets in domains['world_targets'].items():
                assert domains['keys'][name] == preview['domains'][name]['keys']
                passage = through_aperture(data['position_world'], targets, corners, axes)
                original = np.array(data['visibility_masks'][name], dtype=bool)
                visible = passage & original
                masks[name] = dict(portal_mask=passage.astype(int).tolist(),
                                   visibility_mask=visible.astype(int).tolist(),
                                   old_visible=int(original.sum()), visible=int(visible.sum()),
                                   removed_by_portal=int((original & ~passage).sum()))
            row['sensors'][sensor] = masks
        for name in domains['keys']:
            mask = np.logical_or.reduce([np.array(s[name]['visibility_mask'], dtype=bool)
                                         for s in row['sensors'].values()])
            unknown = np.array(preview['domains'][name]['unknown_mask'], dtype=bool)
            row['domains'][name] = dict(union_mask=mask.astype(int).tolist(),
                                       unknown_denominator=int(unknown.sum()),
                                       potential=int((mask & unknown).sum()))
        result['cells'].append(row)
    baseline = result['cells'][0]
    assert baseline['case'] == 'baseline'
    for row in result['cells']:
        for name, data in row['domains'].items():
            old = np.array(baseline['domains'][name]['union_mask'], dtype=bool)
            new = np.array(data['union_mask'], dtype=bool)
            unknown = np.array(preview['domains'][name]['unknown_mask'], dtype=bool)
            data.update(gained=int((new & ~old & unknown).sum()), lost=int((old & ~new & unknown).sum()))
        row['paired_gate'] = (row['domains']['floor']['potential'] > baseline['domains']['floor']['potential']
            and row['domains']['volume']['potential'] >= baseline['domains']['volume']['potential'])
        row['already_guarded'] = row['case'] in native['native_candidate_order']
    result['qualified_guarded_cases'] = [r['case'] for r in result['cells'] if r['paired_gate'] and r['already_guarded']]
    result['complete'] = True
    (ROOT/'portal_qualification.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(json.dumps(dict(cells=[dict(case=r['case'], floor=r['domains']['floor']['potential'],
        volume=r['domains']['volume']['potential'], paired_gate=r['paired_gate'],
        guarded=r['already_guarded']) for r in result['cells']], qualified=result['qualified_guarded_cases'])))


if __name__ == '__main__':
    main()
