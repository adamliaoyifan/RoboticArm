"""Simulator-only pickup source. The destination map never enters this module."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_perception.directed_suction_quality import DirectedSuctionContext
from luggage_perception.observed_suction_domain import ObservedSuctionDomain
from luggage_perception.suction_height_map import HeightMap


def top_grid(points, cell):
    """Whole cells covered by the largest upward horizontal face of the pinned mesh."""
    import shapely
    triangles = points.reshape(-1, 3, 3)
    area = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])[:, 2]
    flat = (area > 0) & (np.ptp(triangles[:, :, 2], axis=1) == 0) & (triangles[:, 0, 2] > 0)
    if not flat.any():
        raise ValueError('TRUTH_NO_FLAT_TOP')
    z = triangles[np.argmax(np.where(flat, area, 0)), 0, 2]
    same = flat & (triangles[:, 0, 2] == z)
    face = shapely.union_all(shapely.polygons(triangles[same, :, :2]))
    low = points.min(axis=0)
    size = np.ptp(points, axis=0)
    shape = tuple(int(np.ceil(x/cell)) for x in size[:2])
    x, y = np.indices(shape)*cell + low[:2, None, None]
    support = shapely.covers(face, shapely.box(x, y, x+cell, y+cell))
    if not support.any():
        raise ValueError('TRUTH_NO_SUPPORTED_CELLS')
    return low, size, z, support


def sample(state, arrival, world_from_container, grid, model):
    from luggage_msgs.msg import DetectedLuggage
    if state['phase'] != 'PICKUP' or state['arrival'] != vars(arrival):
        raise ValueError('TRUTH_INACTIVE_ARRIVAL')
    low, size, z, support = grid
    pose = state['pose']
    frame = world_from_container
    body = Rotation.from_matrix(frame[:3, :3]) * Rotation.from_quat(pose[3:])
    u, v, n = body.as_matrix().T
    offset = frame[:3, :3] @ pose[:3] + frame[:3, 3]
    center = offset + body.apply(low + size/2)
    top = offset + body.apply([*(low + size/2)[:2], z])
    cell = model.cell_size_m
    origin = low[:2] + [u @ offset, v @ offset]
    domain = ObservedSuctionDomain(arrival.model_name, arrival.model_name,
        arrival.generation, state['sim_ns'], 'world', model.model_version, model.identity_hash,
        center, body.as_quat(), size, u, v, n, -n @ top, origin, cell, support.shape,
        support.tobytes())
    heights = np.where(support, 0., np.nan)
    cells = np.flatnonzero(support)
    uv = origin + (np.argwhere(support)+.5)*cell
    hmap = HeightMap(cell, *origin, *support.shape, support.astype(np.int32), heights, heights,
        support.astype(np.uint8), support, np.where(support[..., None], n, np.nan),
        u, v, n, domain.plane_offset_world_m, np.arange(len(cells)), np.arange(len(cells)+1),
        cells, np.zeros(len(cells)), uv)
    box = DetectedLuggage(id=domain.box_id, width=float(size[0]), depth=float(size[1]),
        height=float(size[2]), yaw_valid=True, aspect_ratio=float(max(size[:2])/min(size[:2])),
        top_surface_valid=True, top_surface_confidence=1., height_valid=True, height_confidence=1.,
        height_source=DetectedLuggage.HEIGHT_SOURCE_MEASURED_SUPPORT)
    box.header.frame_id = 'world'
    box.header.stamp.sec, box.header.stamp.nanosec = divmod(state['sim_ns'], 10**9)
    for target, xyz in ((box.pose, center), (box.top_surface_pose, top)):
        target.position.x, target.position.y, target.position.z = map(float, xyz)
        q = target.orientation
        q.x, q.y, q.z, q.w = domain.box_quaternion_xyzw
    return box, DirectedSuctionContext(domain, hmap, model)


class PickupWindow:
    """Require continuous support for one 10 Hz scan before sampling the pickup."""

    def __init__(self):
        self.arrival = self.since = self.last = None

    def observe(self, state):
        if (state['phase'] != 'PICKUP' or state['contacts'] <= 0
                or not np.linalg.norm(state['twist'][:3]) <= .02
                or not np.linalg.norm(state['twist'][3:]) <= .05):
            self.last = None
            return False
        if self.last != state['seq'] - 1 or state['arrival'] != self.arrival:
            self.since = state['sim_ns']
            self.arrival = state['arrival']
        self.last = state['seq']
        return state['sim_ns'] - self.since >= 100_000_000


def register(node, cycle, output, *, lifetime_s=None):
    from luggage_msgs.msg import SuctionTopDomainV2
    from luggage_msgs.srv import DetectLuggage, EvaluateDirectedSuctionV2
    from luggage_perception.directed_suction_service import DirectedSuctionService
    from luggage_perception.frozen_suction_service import register_frozen_suction_services
    from luggage_perception.ros_suction_domain import domain_to_message

    cycle.truth_window = PickupWindow()
    model = cycle.contact_model
    grid = top_grid(cycle.surface.points, model.cell_size_m)
    quality = DirectedSuctionService()
    publisher = node.create_publisher(SuctionTopDomainV2, '/luggage/suction_top_domain_v2', 1)

    def detect(request, response):
        state, arrival = cycle.state, cycle.pickup.cargo.current
        if not state or arrival is None or state['phase'] != 'PICKUP':
            response.message = 'TRUTH_NO_ACTIVE_PICKUP'
            return response
        # Let wait_observed_detection retry while the same step thread keeps running.
        if state['arrival'] != vars(arrival) or not state['truth_ready']:
            response.message = 'TRUTH_PICKUP_NOT_SETTLED'
            return response
        box, context = sample(state, arrival, cycle.scene.container, grid, model)
        quality.replace_context(context)
        publisher.publish(domain_to_message(context.domain))
        with (Path(output)/'truth_pickup.jsonl').open('a') as log:
            log.write(json.dumps(dict(seq=state['seq'], sim_ns=state['sim_ns'],
                epoch=state['epoch'], arrival=vars(arrival), domain=context.domain_sha256,
                size=grid[1].tolist(), pose=state['pose'], supported_cells=int(grid[3].sum())))+'\n')
        response.success, response.luggage, response.message = True, [box], 'SIMULATION_TRUTH'
        return response

    node.create_service(DetectLuggage, '/luggage_detector/detect_luggage', detect)
    node.create_service(EvaluateDirectedSuctionV2, '/luggage/evaluate_directed_suction_v2', quality.handle)
    return register_frozen_suction_services(node, context_provider=quality.context_snapshot,
                                            model_provider=lambda: model, lifetime_s=lifetime_s)


def settled_pickup_step(steps, seq):
    window = PickupWindow()
    for state in steps:
        if state['seq'] > seq:
            break
        ready = window.observe(state)
        if state['seq'] == seq:
            if not ready:
                raise ValueError('TRUTH_SOURCE_MISMATCH')
            return state
    raise ValueError('TRUTH_STEP_MISSING')


def verify_sample(world, request, domain, arrival, hello, *, steps=None):
    """Recompute from the pinned mesh and the actual submitted step."""
    from ament_index_python.packages import get_package_share_directory
    from luggage_description.suction_contact_model import load_suction_contact_model
    from luggage_perception.ros_suction_domain import domain_to_message
    from .contact_surface import ContactSurface
    from .entity import Arrival
    from .step_trace import iter_steps
    from research.newton_scene.motion_replay import model_inputs

    with (world/'truth_pickup.jsonl').open() as stream:
        row, = [r for r in map(json.loads, stream) if r['domain'] == request.observation_id]
    state = settled_pickup_step(iter_steps(world) if steps is None else steps, row['seq'])
    if (state['arrival'] != arrival or row['arrival'] != arrival or row['sim_ns'] != state['sim_ns']
            or row['epoch'] != hello['epoch'] or row['pose'] != state['pose']
            or (world/'camera_inputs.json').exists()):
        raise ValueError('TRUTH_SOURCE_MISMATCH')
    platform = json.loads((world/'platform.json').read_bytes())
    assets = Path(platform['cargo']).parents[2]
    config = Path(get_package_share_directory('luggage_description'))/'config/suction_contact_model.yaml'
    model = load_suction_contact_model(config)
    mesh = ContactSurface.load(assets, hello['dt_ns']//10**6, model)
    grid = top_grid(mesh.points, model.cell_size_m)
    _, fk = model_inputs(assets)
    box, context = sample(state, Arrival(**arrival), np.array(fk['frames']['container_link']), grid, model)
    if (box != request.detection or domain != domain_to_message(context.domain)
            or row['size'] != grid[1].tolist() or row['supported_cells'] != int(grid[3].sum())):
        raise ValueError('TRUTH_GEOMETRY_MISMATCH')
    return row
