"""Save an observed map without resetting, freezing or replacing the live owner."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import yaml

from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_mapping.composition import self_mask_node_kwargs
from luggage_mapping.configuration import MapOwnerConfiguration, lidar_dependencies
from luggage_mapping.prescan import FILES, digest

PREFIX = '/uld_occ_observer'


def project(folder, epoch):
    # Re-open the exact saved tree in an offline store. A later live lease
    # could already contain a different set of returns.
    cli = Path(get_package_prefix('uld_occ_observer'))/'lib/uld_occ_observer/observer_cli'
    commands = folder/'commands.json'
    result = folder/'projection.yaml'
    commands.write_text(json.dumps([
        dict(op='restore', path=str(folder/'map.checkpoint'), expected_epoch=1),
        dict(op='acquire', now_ns=time.time_ns(), allow_stale=True),
        dict(op='surface'), dict(op='release')]))
    subprocess.run([cli, '--geometry', folder/'geometry.yaml', '--config', folder/'observer.yaml',
                    '--commands', commands, '--out', result], check=True, timeout=120)
    rows = yaml.load(result.read_bytes(), Loader=yaml.CSafeLoader)
    identity = rows[2]['identity']
    if (identity != rows[1]['identity'] or not identity['observed_revision']
            or identity['initialization_id'] or identity['clock_domain'] != 'ros'):
        raise ValueError('需要实测预扫描地图')
    identity['epoch'] = epoch  # offline restore used its own epoch
    g = descriptor_from_scene_config(yaml.safe_load((folder/'scene.yaml').read_text()))
    if identity['geometry_hash'] != g.geometry_hash:
        raise ValueError('现场几何与地图不匹配')
    step = yaml.safe_load((folder/'observer.yaml').read_text())['resolution_m']
    height = np.full((round(g.width/step), round(g.length/step)), np.nan, dtype='f4')
    for row in rows[2]['data']:
        if row['has_occupied']:
            height[row['y'], row['x']] = row['top_z'] - g.floor_z
    np.savez_compressed(folder/'surface.npz', height=height)
    commands.unlink()
    result.unlink()
    return identity, step


def save(node, folder, max_age_ms=2000):
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    from uld_occ_observer.srv import CheckpointObservation, GetValidity, GetSnapshot, ReleaseSnapshot
    from luggage_planning.deploy.manual_preview import owner_id

    def call(name, service, **kwargs):
        client = node.create_client(service, name)
        try:
            if not client.wait_for_service(timeout_sec=5):
                raise ValueError('服务未就绪 ' + name)
            future = client.call_async(service.Request(**kwargs))
            rclpy.spin_until_future_complete(node, future, timeout_sec=60)
            if not future.done():
                raise TimeoutError('请求超时，保留目录供检查 ' + name)
            return future.result()
        finally:
            node.destroy_client(client)

    def parameters(name, keys):
        result = call(name+'/get_parameters', GetParameters, names=list(keys))
        return {key: parameter_value_to_python(val) for key, val in zip(keys, result.values, strict=True)}

    planner = parameters('/joint_operation_prepare', [
        'robot_description', 'robot_description_semantic', 'scene_tf_config',
        'observer_geometry_file', 'observer_config_file', 'use_sim_time'])
    xml, semantic, scene, geometry, config, simulated = planner.values()
    inputs = parameters(PREFIX+'/uld_occ_observer',
        ['input_mode', 'optical_frame', 'lidar_cloud_topic', 'lidar_sensor_id', 'lidar_frame'])
    if inputs != dict(input_mode='subscription', optical_frame='', lidar_sensor_id='livox',
                      lidar_frame='livox_frame', lidar_cloud_topic='/luggage/observation/lidar_points'):
        raise ValueError('PRESCAN_LIVOX_ONLY')
    mask_keys = self_mask_node_kwargs(use_sim_time=False, robot_description=xml,
        robot_description_semantic=semantic)['parameters'][0]
    mask = parameters('/observer_self_mask', mask_keys)
    if mask['robot_description_semantic'] != semantic or mask['use_sim_time'] is not False:
        raise ValueError('PRESCAN_SELF_MASK_MODEL_MISMATCH')
    before = call(PREFIX+'/get_validity', GetValidity)
    owner = owner_id(node)
    if simulated is not False or before.state != 'VALID' or not xml or not semantic:
        raise ValueError('需要现场模型和 VALID 地图')
    # VALID latches the first good integration, not the age of the latest map.
    fresh = call(PREFIX+'/get_snapshot', GetSnapshot, expected_epoch=before.epoch,
                 max_age_ms=max_age_ms, allow_stale=False)
    if fresh.status != 'OK':
        raise ValueError('预扫描快照不可用 ' + fresh.status)
    released = call(PREFIX+'/release_snapshot', ReleaseSnapshot, handle=fresh.handle)
    if (released.status != 'OK' or fresh.stale or fresh.identity.initialization_id
            or fresh.identity.verified_empty_sha256 or not fresh.identity.observed_revision):
        raise ValueError('需要当前实测地图，不支持声明或验证空区')
    folder.mkdir(parents=True, exist_ok=False)
    for name, source in [('scene.yaml', scene), ('geometry.yaml', geometry), ('observer.yaml', config)]:
        (folder/name).write_bytes(Path(source).read_bytes())
    result = call(PREFIX+'/checkpoint_observation', CheckpointObservation,
                  operation='checkpoint', path=str(folder/'map.checkpoint'), expected_epoch=before.epoch)
    saved_ns = time.time_ns()
    if result.status != 'OK' or result.epoch != before.epoch:
        raise ValueError(result.status)
    after = call(PREFIX+'/get_validity', GetValidity)
    if after.state != 'VALID' or after.epoch != before.epoch or owner_id(node) != owner:
        raise ValueError('保存期间地图来源或状态变化')
    identity, step = project(folder, before.epoch)
    if (identity['config_digest'] != before.config_digest or identity['geometry_hash'] != before.geometry_hash
            or not fresh.identity.last_integrated_stamp_ns <= identity['last_integrated_stamp_ns'] <= saved_ns):
        raise ValueError('地图配置或时间戳不匹配')
    configuration = MapOwnerConfiguration('observer', step, geometry, config)
    dependencies = lidar_dependencies(configuration, xml, self_mask=mask)
    if (dependencies['config_digest'] != identity['config_digest']
            or dependencies['geometry_sha256'] != digest(folder/'geometry.yaml')
            or dependencies['observer_sha256'] != digest(folder/'observer.yaml')):
        raise ValueError('PRESCAN_CONFIG_CHANGED')
    meta = dict(schema='orin_prescan_v2', identity=identity, resolution_m=step, owner_id=owner,
                lidar_dependencies=dependencies,
                saved_ns=saved_ns, checkpoint_sha256=digest(folder/'map.checkpoint'),
                model_sha256=sha256((xml+semantic).encode()).hexdigest(),
                calibration_sha256=sha256(xml.encode()).hexdigest())
    (folder/'metadata.json').write_text(json.dumps(meta, indent=2))
    with (folder/'SHA256SUMS').open('x') as output:
        for name in FILES:
            print(digest(folder/name), name, sep='  ', file=output)
    print(folder, json.dumps(meta, indent=2))
    print('保存时距最后融合秒数', (saved_ns-identity['last_integrated_stamp_ns'])/1e9)
    return meta


if __name__ == '__main__':
    import rclpy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--max-age-ms', type=int, default=2000, help='保存前在线快照最大年龄，默认 2000 ms')
    args = parser.parse_args()
    if args.max_age_ms <= 0:
        parser.error('--max-age-ms 需要正整数')
    rclpy.init(args=[])
    node = rclpy.create_node('packing_save')
    try:
        save(node, args.folder.resolve(), args.max_age_ms)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
