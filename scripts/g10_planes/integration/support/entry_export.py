"""Join immutable R1948 request grids with independent read-only geometry and support."""
import argparse
from collections import Counter, defaultdict
import csv
from dataclasses import asdict
import gzip
from hashlib import sha256
import json
import math
from pathlib import Path
from subprocess import check_output

from ament_index_python.packages import get_package_prefix
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from g10_planes.elevation.entry_fixtures import survey_snapshot
from g10_planes.elevation.entry_layers import propose_layers
from luggage_description.deploy_manifest import semantic_srdf_text
from luggage_description.placement_rotation import PlacementRotation
from luggage_planning.joint_operation.atlas_qualification import raw_model_sha256
from luggage_planning.motion.offline_ik import Urdf
from luggage_planning.place.waypoint_generator import PLACE_RELEASE_GAP_M
from luggage_planning.placement_prior.contracts import Transform

from .entry_diagnostics import VolumeCounts, inspect_window, verdict
from .entry_reach import ReachModel, release_reach
from .held_scene import DESCRIPTION, known_geometry
from .visual.export import CONTENT, CHECKPOINT
from .workload import AUTO, CASES_SHA256, DIRECTIONS, sizes

SCENE = 'fdb555d96f9e4f03aa07afcff53f4b2299ea70e72430f39fbb649f78751e7530'
MODEL = 'c50297bc6b1388753b48e8722cfa49a2b367645030267889ce967bcc4d7108bc'


def field_robot(scene):
    if sha256(scene.read_bytes()).hexdigest() != SCENE:
        raise ValueError('WRONG_FIELD_TRANSFORM')
    helper = Path(get_package_prefix('luggage_description'))/'lib/luggage_description/xacro_robot_with_scene_base'
    xml = check_output([helper, DESCRIPTION/'urdf/elfin_s20_with_camera.urdf.xacro', scene], text=True)
    semantic = semantic_srdf_text((DESCRIPTION/'config/S20_with_camera.srdf').read_text())
    if raw_model_sha256(xml, semantic) != MODEL:
        raise ValueError('WRONG_FIELD_ROBOT')
    frame, = [f for f in yaml.safe_load(scene.read_bytes())['static_transforms']
              if f['parent'] == 'world' and f['child'] == 'container_link']
    world = Transform(frame['translation'], Rotation.from_euler('xyz', frame['rotation_rpy']).as_quat())
    return ReachModel.from_urdf(Urdf(xml)), world


def _counts(zone):
    return {k: int(np.count_nonzero(zone[k])) for k in ('unknown','occupied','inactive','outside','clear')}


def _grid(folder, request):
    grid = request['grid']
    with gzip.open(folder/grid, 'rt') as f:
        rows = csv.reader(f)
        next(rows)
        ids, angles, x, y, z, support, unknown, above, checked, why = zip(*rows)
    metadata = request['diagnostics']
    if (request['targets'] or len(ids) != len(set(ids)) or len(ids) != metadata['enumerated']
            or Counter(why) != metadata['reject_histogram'] or set(why) != {'unknown_above_floor'}
            or set(checked) != {'False'}):
        raise ValueError('UNEXPECTED_LEGACY_GRID')
    yaw = np.degrees(np.array(angles, float)) % 360
    rounded = np.rint(yaw).astype(int) % 360
    allowed = {request['yaw_deg']} if request['pose_id'] != 'auto' else {0,90,180,270}
    if set(rounded) != allowed or not np.allclose((yaw-rounded+180) % 360, 180, atol=1e-7, rtol=0):
        raise ValueError('CHANGED_GRID_YAW')
    return (np.array(ids), rounded, np.array((x,y,z), float).T, np.asarray(support, float),
            np.asarray(unknown, int), np.asarray(above, int), why)


def _inspect(folder, request, robot, snapshot, layers, volume, examples, out):
    grid, wdh, name = request['grid'], tuple(request['wdh']), request['case_id']
    ids, yaw, centers, ratio, unknown, penetration, why = _grid(folder, request)
    geometry = known_geometry(wdh)
    attachment = Transform(geometry.t_tool_box_translation, geometry.t_tool_box_quaternion_xyzw)
    best = request['diagnostics']['best_rejected']
    body = {}
    release = {}
    gap = np.full(len(ids), np.nan)
    tool = np.empty_like(centers)
    extent = np.empty_like(centers)
    poses = np.empty(len(ids), dtype='<U3')
    for degrees in np.unique(yaw):
        rot = PlacementRotation(math.radians(int(degrees)), request['pose_id'] in ('WHD', 'HWD'))
        if request['pose_id'] not in (rot.pose_id, 'auto'):
            raise ValueError('WRONG_DIRECTION')
        chosen = yaw == degrees
        poses[chosen] = rot.pose_id
        size = np.asarray(rot.extents(wdh))
        extent[chosen] = size
        pts = centers[chosen]
        reach = release_reach(*robot, rot, wdh, attachment, pts)
        gap[chosen] = reach.gap_m
        tool[chosen] = reach.tool_xyz_m
        for zone, dz in ((body,0.), (release,PLACE_RELEASE_GAP_M)):
            for key, values in volume.query(pts, size, dz=dz).items():
                if key not in zone:
                    zone[key] = np.empty(len(ids), values.dtype)
                zone[key][chosen] = values

    # Exact nominal targets for the offset study. E5A instead bounds all
    # tolerances for early rejection. Neither operation proves an IK solution.
    if not np.isfinite(gap).all():
        raise ValueError('UNBOUND_RELEASE_GEOMETRY')
    excluded = gap > 1e-9
    aperture = ((centers[:,0]+extent[:,0]/2 <= 1e-9)
                & (centers[:,1]-extent[:,1]/2 >= -.928-1e-9)
                & (centers[:,1]+extent[:,1]/2 <= .398+1e-9))
    labels = defaultdict(list)

    def locate(label, position, degrees):
        hits = np.flatnonzero((yaw == degrees) & (np.abs(centers-position) < 1e-8).all(axis=1))
        if len(hits) != 1:
            raise ValueError('UNBOUND_POSITION:'+label)
        labels[int(hits[0])].append(label)

    locate('legacy', best['center_container'], round(math.degrees(best['heading_rad'])) % 360)
    if name == 'carryon' and request['pose_id'] != 'auto':
        for key, target in examples.items():
            direction, title = key.split()
            if direction == Path(grid).name.split('.')[0]:
                locate(title, np.asarray(target['center_mm']) / 1000, request['yaw_deg'])

    # Diagnostic representative only. Keep the historical best even if a closer
    # position has less same-height overlap or the opposite heading.
    if aperture.any():
        keep = aperture & ~excluded & body['clear'] & release['clear']
        pool = np.flatnonzero(keep if keep.any() else aperture)
        i = int(pool[np.argmax(ratio[pool])])
        labels[i].append('entrance_review')

    candidates = []
    for i, tags in labels.items():
        row = dict(source=CONTENT, scene=SCENE, model=MODEL, case_id=name, wdh=wdh, grid=grid,
                   candidate_id=str(ids[i]), labels=tags, pose=str(poses[i]), yaw_deg=int(yaw[i]),
                   center_container=centers[i].tolist(), bottom_z_container=float(centers[i,2]-extent[i,2]/2),
                   extent=extent[i].tolist(), tcp_from_box=asdict(attachment), first=why[i],
                   nominal_gap_m=float(gap[i]), reach='excluded' if excluded[i] else 'undetermined',
                   tool_xyz_world=tool[i].tolist(), entry=bool(aperture[i]),
                   inward_m=float(centers[i,0]-volume.origin[0]), body=verdict(body,i),
                   release=verdict(release,i), raw_ratio=float(ratio[i]))
        row.update(inspect_window(snapshot, layers, volume, row))
        candidates.append(row)

    # Row order is the legacy ID order. No motion checks are launched here.
    trace = Path(grid).with_suffix('.npz')
    (out/trace).parent.mkdir(exist_ok=True)
    np.savez_compressed(out/trace, candidate_id=ids, yaw_deg=yaw, centers=centers, ratio=ratio,
        unknown_columns=unknown, penetration=penetration, nominal_gap_m=gap, excluded=excluded,
        entry=aperture, **{'body_'+k:v for k,v in body.items()}, **{'release_'+k:v for k,v in release.items()})
    return dict(grid=grid, case_id=name, pose_id=request['pose_id'], yaw_deg=request['yaw_deg'],
                first=dict(Counter(why)), windows=len(ids), ordered_ids=sha256('\n'.join(ids).encode()).hexdigest(),
                trace=str(trace), body=_counts(body), release=_counts(release), candidates=candidates,
                nominal_excluded=int(excluded.sum()), motion_calls=0, support='missing',
                status='no_admitted_candidate', execution_permit=False)


def export(survey, references, out):
    snapshot = survey_snapshot(survey)
    meta = json.loads((survey/'source.json').read_bytes())
    if (meta['cases'] != CASES_SHA256 or meta['checkpoint'] != CHECKPOINT
            or snapshot.source.content_sha256 != CONTENT or references['model_sha256'] != MODEL):
        raise ValueError('CHANGED_FIELD_SOURCE')
    robot = field_robot(Path(meta['path'])/'scene.yaml')
    layers = propose_layers(snapshot)
    volume = VolumeCounts(snapshot)
    rows = []
    for name, wdh in sizes().items():
        requests = [json.loads(line) for line in (survey/name/'requests.jsonl').read_text().splitlines()]
        if [(r['pose_id'],r['yaw_deg']) for r in requests] != [*DIRECTIONS,AUTO]:
            raise ValueError('INCOMPLETE_GRID')
        for request in requests:
            grid = f"{name}/{request['pose_id']}-{request['yaw_deg']}.csv.gz"
            if (request['case_id'] != name or tuple(request['wdh']) != wdh or request['grid'] != grid
                    or request['source'] != CONTENT):
                raise ValueError('MIXED_SURVEY')
            rows.append(_inspect(survey, request, robot, snapshot, layers, volume, references['poses'], out))
    result = dict(source=CONTENT, model=MODEL, scene=SCENE, checkpoint=CHECKPOINT, requests=rows,
                  world_from_container=asdict(robot[1]), execution_permit=False)
    with (out/'entry.json').open('x') as stream:
        json.dump(result, stream, allow_nan=False, separators=(',',':'))
    return result


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('survey', type=Path)
    cli.add_argument('references', type=Path)
    cli.add_argument('output', type=Path)
    args = cli.parse_args()
    args.output.mkdir()
    export(args.survey, json.loads(args.references.read_bytes()), args.output)
