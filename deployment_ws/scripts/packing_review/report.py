"""Offline HTML renderer for a verified H2 handoff or a diagnostic OCC export."""
import argparse
from base64 import b64encode
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
LITE = HERE.parent / 'orin_web_lite'
SITE = HERE.parents[2] / 'src/luggage_description/config/scene_tf_site_20261210.yaml'


def archived_map(folder, scene=SITE):
    if (folder/'surface.npz').exists() or (folder/'map.checkpoint').exists():
        from luggage_mapping.prescan import load_bundle
        meta = load_bundle(folder, scene)
        with np.load(folder/'surface.npz', allow_pickle=False) as arrays:
            return meta['identity'], meta['resolution_m'], arrays['height']
    if (folder/'scene_tf_site_20261210.yaml').exists() and (
            (folder/'scene_tf_site_20261210.yaml').read_bytes() != scene.read_bytes()):
        raise ValueError('历史地图与当前场景不一致')
    manifest = {name: digest for digest, name in
                (line.split(maxsplit=1) for line in (folder/'SHA256SUMS').read_text().splitlines())}
    for name in ('metadata.json', 'volume.npz'):
        if sha256((folder/name).read_bytes()).hexdigest() != manifest[name]:
            raise ValueError('地图归档校验失败')
    meta = json.loads((folder/'metadata.json').read_text())
    with np.load(folder/'volume.npz', allow_pickle=False) as arrays:
        return meta['identity'], meta['resolution_m'], arrays['height']


def trajectory_frames(plan, model):
    frames = []
    for leg in plan.legs:
        trajectory = leg.trajectory.trajectory
        names = list(trajectory.joint_names)
        if sorted(names) != sorted(model.names) or not trajectory.points:
            raise ValueError('轨迹关节或采样点缺失')
        indices = [names.index(name) for name in model.names]
        for point in trajectory.points:
            if len(point.positions) != len(indices) or not np.isfinite(point.positions).all():
                raise ValueError('无效关节数据')
            stamp = point.time_from_start
            frames.append(dict(phase=leg.phase, leg=leg.name, seconds=stamp.sec+stamp.nanosec*1e-9,
                               pose=model.state([point.positions[i] for i in indices])))
    if not frames:
        raise ValueError('无轨迹')
    return frames


def handoff(folder, scene, model):
    from luggage_planning.deploy.manual_handoff import read_handoff, read_snapshot
    return plan_view(folder, scene, model, read_handoff(folder), read_snapshot(folder))


def box_layer(plan):
    from luggage_description.payload_geometry.transforms import rotate_vector

    def corners(position, rotation, dimensions):
        # Corner index bits 0, 1, 2 select the positive X, Y, Z faces.
        points = []
        for i in range(8):
            local = [size * (.5 if i & (1 << axis) else -.5)
                     for axis, size in enumerate(dimensions)]
            points.append([a+b for a, b in zip(position, rotate_vector(rotation, local))])
        return points

    source, dest = plan.world_from_pick_box, plan.world_from_settled_box
    geometry = plan.predicted_attachment
    measured = geometry.measured_dimensions_wdh
    bound = geometry.conservative.dimensions_wdh
    envelope = geometry.conservative_pose_at_box(source.translation, source.quaternion_xyzw)
    return dict(target=source.translation, pick=plan.world_from_pick_tool.translation,
                settled=dest.translation, measured=measured, bound=bound,
                sourceCorners=corners(source.translation, source.quaternion_xyzw, measured),
                boundCorners=corners(*envelope, bound),
                destinationCorners=corners(dest.translation, dest.quaternion_xyzw, measured))


def verified_plan(folder, scene, receipt, snap):
    from luggage_planning.deploy.manual_preview import validate_plan
    from luggage_msgs.srv import PrepareJointOperationV2, CheckPreparedOperationV2
    from rclpy.serialization import deserialize_message

    if receipt['placement_mode'] != 'stack' or sha256(scene.read_bytes()).hexdigest() != receipt['scene_sha256']:
        raise ValueError('任务或标定场景不匹配')
    req = deserialize_message((folder/'prepare.cdr').read_bytes(), PrepareJointOperationV2.Request)
    response = deserialize_message((folder/'prepared.cdr').read_bytes(), PrepareJointOperationV2.Response)
    checked = deserialize_message((folder/'checked.cdr').read_bytes(), CheckPreparedOperationV2.Response)
    plan = validate_plan(req, response, checked, snap)
    if (receipt['request_id'] != req.request_id or receipt['arrival_id'] != req.detection.id
            or receipt['plan_digest'] != plan.plan_digest or receipt['certificate_id'] != plan.certificate_id
            or receipt['placement_mode'] != req.placement_task_mode):
        raise ValueError('交接记录和轨迹不匹配')
    return plan, response


def plan_view(folder, scene, model, receipt, snap):
    plan, response = verified_plan(folder, scene, receipt, snap)
    volume = snap.volume
    occ = np.frombuffer(volume.states, 'u1').reshape(volume.dimensions_xyz[::-1]) == 2
    heights = np.where(occ.any(axis=0), (len(occ)-occ[::-1].argmax(axis=0))*volume.resolution_m, np.nan)
    offset = plan.world_from_pick_box.inverse().compose(plan.world_from_pick_tool)
    poses = dict(**box_layer(plan), offset=offset.translation,
                 release=plan.world_from_place_tool.translation)
    return receipt, volume.resolution_m, heights, trajectory_frames(response.plan, model), poses


def make_report(folder, output, scene=SITE, index=None, *, archive=False, study=None):
    from luggage_description.container_geometry import descriptor_from_scene_config
    from perception_web.scene import Scene
    from live_scene import encode_grid

    config = yaml.safe_load(scene.read_text())
    geometry = descriptor_from_scene_config(config)
    model = Scene(scene, config)
    if archive:
        receipt, step, heights = archived_map(folder, scene)
        frames, poses = [], None
    elif study:
        receipt, step, heights, frames, poses = plan_view(folder, scene, model, *study)
    else:
        receipt, step, heights, frames, poses = handoff(folder, scene, model)
    if (receipt['geometry_hash'] != geometry.geometry_hash or step <= 0 or
            heights.shape != (round(2*geometry.half_y/step), round(2*geometry.half_x/step))):
        raise ValueError('快照与 ULD 几何不匹配')
    meta = dict(**model.meta, shape=heights.shape, resolution=step,
                origin=[-geometry.half_x, -geometry.half_y, geometry.floor_z],
                floorY=geometry.chamfer.floor_y if geometry.chamfer else geometry.half_y,
                height=geometry.height, reference=model.state(model.home))
    payload = dict(staticStudy=bool(study), meta=meta, poses=poses, frames=frames, index=index, epoch=receipt['epoch'],
                   revision=receipt.get('revision', receipt.get('map_revision')),
                   profile=receipt.get('profile_sha256'), instance=receipt.get('instance_id'),
                   request=receipt.get('request_id'), digest=receipt.get('plan_digest'),
                   mesh=b64encode(model.binary).decode(),
                   grid=b64encode(encode_grid(heights, np.isfinite(heights))).decode())
    html = (HERE/'review.html').read_text().replace('/*RENDERER*/', (LITE/'render.js').read_text())
    html = html.replace('/*PAYLOAD*/', json.dumps(payload, allow_nan=False).replace('<', r'\u003c'))
    with output.open('x', encoding='utf-8') as stream:
        stream.write(html)
    if index and poses:
        view = dict(scene=receipt['scene_sha256'], box=receipt['arrival_id'],
                    revision=payload['revision'], static=bool(study), plan=poses)
        with (output.parent/'box-view.json').open('x') as stream:
            json.dump(view, stream, allow_nan=False)
    return receipt


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('map', 'review'))
    parser.add_argument('folder', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--scene', type=Path, default=SITE)
    args = parser.parse_args()
    make_report(args.folder, args.output, args.scene, archive=args.mode == 'map')
    print(args.output.resolve().as_uri())
