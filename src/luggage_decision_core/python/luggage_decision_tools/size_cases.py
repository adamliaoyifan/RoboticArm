"""One non-scored D14 arrival at the shared synthetic pickup station."""
import argparse
from functools import partial
import gzip
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_perception.directed_suction_quality import DirectedSuctionContext

from .buffer import state_digest
from .evidence import atomic_json, sha256
from .frozen_inputs import restore_single
from .inputs import matrix_receipt, read_matrix, validate_box


# One-based arrival indices in PLANNING_CPP_JOINT_5S_PRS_MATRIX_20261212.json.
ITEM_IDS = tuple(f'A{i:02d}' for i in range(1, 11)) + ('B01', 'B02', 'B03', 'B05')
HISTORY = {'A02': 'A2_seed0', 'B02': 'B2_seed0'}
INPUTS_SHA256 = '67a4aebfd52c91c3edd66d6d68e6b89d3c13ab736069e1576a13ac70b06ffd7a'
IDEAL_TOP = 'ideal flat fully supported synthetic top, same physical suction model'


def _frozen_bytes(matrix, path):
    data = Path(path).read_bytes()
    if sha256(data) != matrix['files'][str(path)]['sha256']:
        raise ValueError('FROZEN_INPUT_HASH_MISMATCH:' + str(path))
    return data


def _sequence(matrix, item_id):
    if item_id not in ITEM_IDS:
        raise ValueError('ITEM_NOT_IN_D14')
    return next(row for row in matrix['sequences'] if row['id'] == item_id[0])


def size_item(matrix, item_id):
    """Require exact source WDH in metres and an empty step-one initial state."""
    sequence = _sequence(matrix, item_id)
    workload = json.loads(_frozen_bytes(matrix, sequence['workload']))
    state = json.loads(_frozen_bytes(matrix, sequence['initial_state']))
    index = int(item_id[1:]) - 1
    item = sequence['items'][index]
    validate_box(item)
    if workload['contact'] != IDEAL_TOP or item != workload['items'][index]:
        raise ValueError('FROZEN_SIZE_OR_VISIBILITY_MISMATCH')
    if (state['step'] != 1 or state['placed_world'] != [] or state['start_joints'] is not None
            or state['parent_certificate_id'] is not None or state['item'] != workload['items'][0]
            or state['workload_sha256'] != matrix['files'][sequence['workload']]['sha256']):
        raise ValueError('INVALID_EMPTY_INITIAL_STATE')
    return item


def synthetic_context(station, item):
    """Reproduce runner_gen1/fixture.py's ideal rigid box at the frozen station.

    Only the fixed D14 workload declares a completely visible, planar top.
    A measured or incomplete observation must retain its own context.
    """
    from luggage_perception.observed_suction_domain import MAX_DOMAIN_CELLS, ObservedSuctionDomain
    from luggage_perception.suction_height_map import HeightMap

    validate_box(item)
    original, model = station.domain, station._model
    wdh = tuple(item['dimensions_wdh'])
    support_z_world = original.box_xyz_world[2] - original.box_wdh[2] / 2
    center = (*original.box_xyz_world[:2], support_z_world + wdh[2] / 2)
    top_z_world = support_z_world + wdh[2]
    u, v, normal = Rotation.from_quat(original.box_quaternion_xyzw).as_matrix().T
    if not np.allclose(normal, (0., 0., 1.), rtol=0, atol=1e-8):
        raise ValueError('UPRIGHT_STATION_REQUIRED')
    cell = model.cell_size_m
    # Edge strips narrower than a complete cell grant no support.
    shape = tuple(math.floor(length / cell) for length in wdh[:2])
    if min(shape) < 1 or math.prod(shape) > MAX_DOMAIN_CELLS:
        raise ValueError('INVALID_SYNTHETIC_TOP_GRID')
    origin = tuple(np.array([u @ center, v @ center]) - np.array(shape) * cell / 2)
    domain = ObservedSuctionDomain(
        item['id'], item['id'], 1, original.stamp_ns, 'world',
        model.model_version, model.identity_hash, center, original.box_quaternion_xyzw,
        wdh, tuple(u), tuple(v), tuple(normal), -top_z_world, origin, cell, shape,
        bytes([1]) * math.prod(shape))
    grid = HeightMap(
        cell, *origin, *shape, valid_count=np.ones(shape, np.int32),
        median_h=np.zeros(shape), smooth_h=np.zeros(shape),
        plane_label=np.ones(shape, np.uint8), mask_member=np.ones(shape, bool),
        local_normal=np.broadcast_to(normal, shape + (3,)).copy(),
        u_axis=u, v_axis=v, normal=normal, plane_d=-top_z_world,
        point_ids=np.array([], int), point_cell_bounds=np.array([0], int),
        point_cells=np.array([], int), point_h=np.array([], float),
        point_uv=np.empty((0, 2)))
    return _SizeSuctionContext(domain, grid, model, pickup_view_reason='SYNTHETIC_OFFLINE_NO_CAMERA')


def validate_quality(context, quality):
    """Bind an accepted contact to this observation, policy and sample grid."""
    from luggage_perception.observed_contact_footprint import check_observed_contact_footprint

    if quality.evidence_sha256 != quality.evidence_digest():
        raise ValueError('QUALITY_RECEIPT_SHA_MISMATCH')
    if (quality.domain_sha256, quality.samples_sha256, quality.quality_policy_sha256) != (
            context.domain_sha256, context.samples_sha256, context.policy_sha256):
        raise ValueError('QUALITY_OBSERVATION_MISMATCH')
    if not quality.accepted:
        raise ValueError('CONTACT_NOT_ACCEPTED')
    world_tool = np.asarray(quality.world_from_contact_frame).reshape(4, 4)
    domain = context.domain
    if not check_observed_contact_footprint(domain, context._model, world_tool).contained:
        raise ValueError('CONTACT_OUTSIDE_OBSERVED_TOP')
    if (not np.allclose(world_tool[:3, 3], domain.world_point(quality.query_uv), atol=1e-9, rtol=0)
            or not np.allclose(-world_tool[:3, 2], domain.normal_world, atol=1e-9, rtol=0)):
        raise ValueError('CONTACT_OFF_SYNTHETIC_PLANE')
    return world_tool


class _SizeSuctionContext(DirectedSuctionContext):
    """Apply D14's additional binding checks only to synthetic observations."""

    def evaluate(self, uv, yaw_rad, **options):
        quality = super().evaluate(uv, yaw_rad, **options)
        if quality.accepted:
            validate_quality(self, quality)
        return quality


def _detection(domain):
    from luggage_msgs.msg import DetectedLuggage

    width, depth, height = domain.box_wdh
    box = DetectedLuggage(id=domain.instance_id, width=width, depth=depth, height=height,
                          aspect_ratio=max(width, depth) / min(width, depth), yaw_valid=True,
                          top_surface_valid=True, top_surface_confidence=1.,
                          height_valid=True, height_confidence=1.,
                          height_source=DetectedLuggage.HEIGHT_SOURCE_CONFIGURED_SUPPORT)
    box.header.frame_id = domain.frame_id
    box.header.stamp.sec, box.header.stamp.nanosec = divmod(domain.stamp_ns, 10**9)
    for pose in (box.pose, box.top_surface_pose):
        pose.position.x, pose.position.y, pose.position.z = domain.box_xyz_world
        q = pose.orientation
        q.x, q.y, q.z, q.w = domain.box_quaternion_xyzw
    box.top_surface_pose.position.z = -domain.plane_offset_world_m
    return box


def _check_history(matrix, fixture, item, context):
    """Compare a fresh station observation against the retained second arrival."""
    path = fixture['source'] / 'synthetic_inputs/state.json.gz'
    state = json.loads(gzip.decompress(_frozen_bytes(matrix, path)))
    archived = fixture['context']
    if (state['step'] != 2 or state['item'] != item or len(state['placed_world']) != 1
            or state['start_joints'] != list(fixture['request'].start_joints)
            or archived.domain != context.domain
            or archived.samples_sha256 != context.samples_sha256
            or archived.policy_sha256 != context.policy_sha256):
        raise ValueError('SECOND_ARRIVAL_HISTORY_MISMATCH')
    previous = state['placed_world'][0]['geometry']
    retained = json.loads(fixture['snapshot'].volume.cargo_geometry_json[0])['geometry']
    if previous != retained:
        raise ValueError('HISTORICAL_CARGO_MISMATCH')


def validate_size_fixture(fixture):
    """Reject stale permissions or input swaps before contact proposal."""
    request = fixture['request']
    context = fixture['context']
    domain = context.domain
    receipt = fixture['size_receipt']
    if (request.detection != _detection(domain)
            or request.generation != domain.generation
            or domain.instance_id != domain.box_id or domain.box_id != receipt['box_id']
            or list(domain.box_wdh) != receipt['dimensions_wdh']
            or not domain.cells().all()):
        raise ValueError('SYNTHETIC_BOX_OR_TOP_MISMATCH')
    identity = dict(receipt)
    observation = identity.pop('observation_id')
    if (request.observation_id != observation or observation != state_digest(identity)
            or request.request_id != receipt['request_id']
            or list(request.start_joints) != receipt['start_joints']
            or domain.digest() != receipt['domain_sha256']
            or context.samples_sha256 != receipt['samples_sha256']
            or context.policy_sha256 != receipt['policy_sha256']
            or sha256(fixture['raw_scene']) != receipt['scene_sha256']
            or fixture['snapshot'].source.content_sha256 != receipt['map_sha256']):
        raise ValueError('SIZE_OBSERVATION_MISMATCH')


def restore_size(matrix, item_id, *, replay_tools, restore_tools, history=False):
    """Keep the P0-A scene and map. Only replace the one presented arrival."""
    from rclpy.serialization import serialize_message

    if history and item_id not in HISTORY:
        raise ValueError('HISTORY_REQUIRES_A02_OR_B02')
    item = size_item(matrix, item_id)
    sequence = _sequence(matrix, item_id)
    restore = partial(restore_single, matrix, replay_tools=replay_tools, restore_tools=restore_tools)
    fixture = restore('inputs03_seed0')
    context = synthetic_context(fixture['context'], item)
    domain = context.domain
    source_unit = HISTORY[item_id] if history else 'inputs03_seed0'
    if history:
        fixture = restore(source_unit)
    placed = len(fixture['snapshot'].volume.cargo_geometry_json)
    if placed != int(history):
        raise ValueError('UNEXPECTED_PREVIOUS_CARGO')
    if history:
        _check_history(matrix, fixture, item, context)

    request = fixture['request']
    source_request_id = request.request_id
    request.request_id = f'p5:{source_unit}:{item_id}'
    request.generation = domain.generation
    request.detection = _detection(domain)
    request.slots = []
    receipt = dict(
        scope='offline synthetic ideal rigid top at one station, no sensor or execution authority',
        item_id=item_id, box_id=item['id'], dimensions_wdh=item['dimensions_wdh'],
        history=history, historical_match=True if history else None, source_unit=source_unit,
        request_id=request.request_id, source_request_id=source_request_id,
        start_joints=list(request.start_joints), placed_count=placed,
        box_xyz_world=list(domain.box_xyz_world), box_quaternion_xyzw=list(domain.box_quaternion_xyzw),
        shape=list(domain.shape), cell_size_m=domain.cell_size_m,
        domain_sha256=context.domain_sha256, samples_sha256=context.samples_sha256,
        policy_sha256=context.policy_sha256, scene_sha256=sha256(fixture['raw_scene']),
        map_sha256=fixture['snapshot'].source.content_sha256,
        initial_state_sha256=matrix['files'][sequence['initial_state']]['sha256'],
        workload_sha256=matrix['files'][sequence['workload']]['sha256'])
    request.observation_id = state_digest(receipt)
    receipt['observation_id'] = request.observation_id
    fixture['launch']['operation_atlas']['parameters']['atlas_mode'] = 'disabled'
    fixture.pop('original_binding', None)
    fixture.pop('case', None)
    fixture.update(context=context, size_receipt=receipt, raw_request=serialize_message(request),
                   provenance=dict(fixture['provenance'], size_case=receipt))
    validate_size_fixture(fixture)
    return fixture


CONFIG_SHA256 = '307e4e6b159f1f6690a0b7f7c8c97e3e7ad8f013ec0555b4ff625b510ac76ae0'


def size_identity(request, receipt, quality, config_sha256):
    """Backend-neutral decision input. Exclude only transport and solver routing."""
    if "motion_backend" in request or "motion_binding_sha256" in request:
        from .curobo_peer import BINDING_SHA
        if (request.get("motion_backend") not in ("traditional", "curobo")
                or request.get("motion_binding_sha256") != BINDING_SHA):
            raise ValueError("SIZE_MOTION_BINDING_MISMATCH")
    inputs = {key: value for key, value in request.items() if key not in (
        'request_start_steady_s', 'scene_cdr_path', 'capture_folder',
        'motion_backend', 'motion_binding_sha256')}
    return state_digest(dict(request=inputs, size=receipt, quality=quality, config=config_sha256))


def check_size_identity(expected, request, receipt, quality, config_sha256):
    if config_sha256 != CONFIG_SHA256 or size_identity(request, receipt, quality, config_sha256) != expected:
        raise ValueError('SIZE_DECISION_IDENTITY_MISMATCH')


def write_size_identity(folder, request, receipt, quality):
    from ament_index_python.packages import get_package_share_directory

    config = Path(get_package_share_directory('luggage_decision_core')) / 'config/search_config.json'
    digest = sha256(config.read_bytes())
    if digest != CONFIG_SHA256:
        raise ValueError('SIZE_SEARCH_CONFIG_MISMATCH')
    atomic_json(folder/'size_identity.json', dict(
        item_id=receipt['item_id'], config_sha256=digest,
        sha256=size_identity(request, receipt, quality, digest)))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--phase', required=True, choices=['readiness'])
    parser.add_argument('--matrix', type=Path, required=True)
    parser.add_argument('--baseline-prefix', type=Path, required=True)
    parser.add_argument('--candidate-prefix', type=Path, required=True)
    parser.add_argument('--domain', type=int, default=224)
    parser.add_argument('--cpus', type=int, nargs=2, default=[10, 11])
    parser.add_argument('--item', choices=ITEM_IDS, required=True)
    parser.add_argument('--history', action='store_true', help='Use A2 or B2 cargo and retreat start')
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--motion-backend', choices=('traditional', 'curobo'))
    parser.add_argument('--motion-source', type=Path)
    parser.add_argument('--robot-config', type=Path)
    parser.add_argument('--curobo-python', type=Path)
    args = parser.parse_args(argv)
    if not args.evidence.is_absolute() or args.evidence.exists():
        parser.error('evidence must be an unused absolute path')
    args.evidence.mkdir(parents=True, exist_ok=False)
    try:
        if args.domain != 224 or args.cpus != [10, 11]:
            raise ValueError('FROZEN_EXECUTION_PROFILE_MISMATCH')
        if args.baseline_prefix.resolve() != Path('/tmp/elfin-planning-demand-v2/install-p0a-closed'):
            raise ValueError('BASELINE_PREFIX_MISMATCH')
        if sha256(args.matrix.read_bytes()) != INPUTS_SHA256:
            raise ValueError('FROZEN_MATRIX_SHA_MISMATCH')
        if args.history and args.item not in HISTORY:
            raise ValueError('HISTORY_REQUIRES_A02_OR_B02')
        from .runtime_identity import verify_runtime
        from .decision_rehearsal import run

        from .motion_profile import paired_profile
        profile = paired_profile(args, size_case=True)
        matrix = read_matrix(args.matrix)
        runtime = verify_runtime(args.baseline_prefix, args.candidate_prefix)
        atomic_json(args.evidence / 'runtime_identity.json', runtime)
        atomic_json(args.evidence / 'input_receipt.json', matrix_receipt(matrix))
        result = run(matrix, args.item, args.evidence / 'decision',
                     args.baseline_prefix, args.candidate_prefix,
                     replay_tools=args.matrix.resolve().parents[2] / 'scripts/production',
                     restore_tools=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/'
                                        'planning_line1_diag_self_collision/20261211'),
                     profile=profile, size_restore=partial(restore_size, history=args.history))
        if result.get('status') in ('INPUT_INVALID', 'CORE_TRANSPORT_FAILURE'):
            code = 2
        else:
            code = 0 if result['verdict'] == 'PASS' else 1
    except (ValueError, KeyError, OSError, RuntimeError) as error:
        result = dict(verdict='BLOCKED', unit=args.item, scoring=False, reasons=[str(error)],
                      error_type=type(error).__name__, status='REHEARSAL_ERROR')
        code = 2
    atomic_json(args.evidence / 'result.json', result)
    print(json.dumps(result))
    return code


if __name__ == '__main__':
    raise SystemExit(main())
