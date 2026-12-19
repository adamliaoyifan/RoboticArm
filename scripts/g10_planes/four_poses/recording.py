"""Generate catalogs and the corresponding real S20 scene without acquiring a robot."""
from base64 import b64encode
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys
from time import perf_counter_ns

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from luggage_description import scene_tf_config_utils as scene
from luggage_planning.joint_operation.study_catalog import freeze_catalog, publish_catalog
from luggage_planning.placement_prior.plane_study import select_plane, study_plane


from prescan_input import D, INPUT, dimensions, load, world


def encoded(array):
    return b64encode(array.tobytes()).decode()


def display_model(snap, surface):
    config, hull, tf = world()
    nx, ny, _ = snap.volume.dimensions_xyz
    heights = surface.surface_z_container
    occupied = surface.state == 'occupied'
    grid = np.zeros((ny, nx), dtype='<u2')
    grid[occupied] = np.rint((heights[occupied] - hull.floor_z)*1000).astype(int)+1
    matrix = np.column_stack((Rotation.from_quat(tf.quaternion_xyzw).as_matrix(), tf.translation))
    identity = np.eye(4)[:3].ravel().tolist()
    position, rpy = scene.robot_base_in_world(config)
    base = np.column_stack((Rotation.from_euler('xyz', rpy).as_matrix(), position))
    reference = dict(armMissing=True, matrices=dict(world=identity, elfin_base_link=base.ravel().tolist(),
                                                    container_link=matrix.ravel().tolist()))
    assert np.count_nonzero(grid) == 11309
    return dict(geometryHash=hull.geometry_hash, hull=scene.container_inner_hull_edges_in_container(config),
                aperture=scene.container_opening_aperture_corners_in_container(config),
                floorY=hull.chamfer.floor_y, origin=list(snap.volume.origin_container), shape=[ny,nx],
                resolution=snap.volume.resolution_m, height=hull.ceiling_z-hull.floor_z, parts=[],
                reference=reference, prescan=dict(grid=encoded(grid), epoch=snap.source.epoch,
                                                revision=snap.source.map_revision))


def panel(model, layers, plane_id, mask):
    key = str(plane_id)
    measured = layers['measured'][key]
    assert sha256(measured).hexdigest() == mask
    face = dict(face_id=key, mask_sha256=mask, measured=b64encode(measured).decode(),
                inferred=encoded(layers['inferred'][key]), inferred_z=layers['inferred_z'][key],
                conflict=encoded(layers['conflict'][key]))
    height, width = model['shape']
    return dict(face_id=key, mask_sha256=mask, faces=[face], width=width, height=height,
                origin=model['origin'], resolution=model['resolution'],
                heights=encoded(layers['heights'].astype('<f4')))


def measure(snap, surface, folder, case, four):
    plane_id, label = int(case[1]), case[-1]
    dims = dimensions(label)
    selected = select_plane(surface, plane_id)
    padding = yaml.safe_load((INPUT/'attachment.yaml').read_bytes())['planar_padding_m']
    binding = dict(session_id=case, version=1, observation=sha256((INPUT/label).read_bytes()).hexdigest(),
                   map=snap.source.content_sha256, mask=selected.mask_sha256)
    tf = world()[2]
    folder.mkdir()
    start = perf_counter_ns()
    study = study_plane(snap, selected, dims, padding_m=padding)
    enumerated = perf_counter_ns()
    if four:
        from luggage_planning.placement_prior.plane_study import append_depth_up
        study = append_depth_up(snap, study)
    extended = perf_counter_ns()
    catalog = freeze_catalog(folder, binding, study, tf)
    frozen = perf_counter_ns()
    report = dict(session_id=case, version=1, catalog_id=catalog, diagnostic='OFFLINE')
    publish_catalog(folder, report)
    end = perf_counter_ns()
    (folder/'summary.json').write_text(json.dumps(report))
    base = json.loads((D/f'{case}-rank.json').read_bytes())
    upright = [p.window.key for p in study.ranked if not getattr(p.window, 'depth_up', False)]
    assert upright == [p['id'] for p in base['ranked']]
    assert [p.window.key for p in study.shortlist] == base['shortlist']
    rows = json.loads((folder/'catalog.json').read_bytes())['items']
    assert len(rows) == 2*len(study.ranked) == len(set(row['id'] for row in rows))
    counts = Counter(row.get('pose_id', 'DWH' if row['heading']%180 else 'WDH') for row in rows)
    return dict(case=case, four=four, counts=dict(counts), mask=selected.mask_sha256,
                upright_ns=enumerated-start, append_ns=extended-enumerated, freeze_ns=frozen-extended,
                publish_ns=end-frozen, total_ns=end-start)


def record(out):
    from packing_review.study_dashboard import digest, projection
    out.mkdir()
    snap, surface = load()
    model = display_model(snap, surface)
    (out/'model.json').write_text(json.dumps(model))
    layers = projection(surface, snap.volume)
    for case in ('P3-A', 'P3-B', 'P1-A', 'P1-B'):
        folder = out/digest(case)
        result = measure(snap, surface, folder, case, True)
        print(json.dumps(result), flush=True)
        face = panel(model, layers, int(case[1]), result['mask'])
        (folder/'panel.json').write_text(json.dumps(face, allow_nan=False))
        (folder/'metrics.json').write_text(json.dumps(result))


if __name__ == '__main__':
    record(Path(sys.argv[1]))
