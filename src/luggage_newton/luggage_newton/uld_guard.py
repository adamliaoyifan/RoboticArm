"""Supplement MoveIt and native certification with the execution ULD triangles."""
from dataclasses import asdict, dataclass
from hashlib import sha256
import json
import time

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_planning.joint_operation.exploration_clearance import CLEARANCE_M, ClearanceRefused
from luggage_planning.joint_operation.tool_arm_acm_policy import TOOL_COLLISION_LINKS
from luggage_planning.motion.moveit_state_validity import sample_states
from luggage_planning.motion.offline_ik import JOINTS, Urdf
from luggage_planning.planning_contract.graph import TimedTrajectory
from research.newton_scene.motion_clearance import MeshDistances, intersection_point, surfaces
from research.newton_scene.motion_replay import model_inputs
from .assets import require_release


_SLACK_M = 1e-10
_QUERY_MARGIN_M = .01
_LOOKAHEAD = 256


def samples(trajectory):
    points = trajectory.points
    if list(trajectory.joint_names) != JOINTS or len(points) < 2:
        raise ValueError('INVALID_ULD_TRAJECTORY')
    path = TimedTrajectory(tuple(JOINTS), tuple(p.positions for p in points),
                           tuple(p.velocities for p in points), tuple(p.accelerations for p in points),
                           tuple(p.time_from_start.sec * 10**9 + p.time_from_start.nanosec for p in points))
    if path.time_from_start_ns[0] != 0:
        raise ValueError('MISSING_ULD_START')
    return sample_states(path)


@dataclass
class _Geometry:
    links: np.ndarray
    rotation: np.ndarray
    xyz: np.ndarray
    bounds: np.ndarray


class UldGuard:
    def __init__(self, assets, xyz, rpy):
        self.asset_sha256 = require_release(assets)
        root, report = model_inputs(assets)
        frame = np.eye(4)
        frame[:3, 3] = xyz
        frame[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
        if not np.allclose(frame, report['frames']['container_link'], atol=1e-7, rtol=0):
            raise ValueError('ULD_FRAME_MISMATCH')
        self.frame = frame
        from .operation import semantic_for
        robot_xml = (root / 'fk/scene.urdf').read_text()
        self.model_sha256 = sha256((robot_xml + semantic_for(robot_xml)).encode()).hexdigest()
        self.arm = Urdf(robot_xml)
        links = (*TOOL_COLLISION_LINKS, *(f'elfin_link{i}' for i in range(1, 7)))
        geometry = dict(surfaces(root, report))
        self.paths = {name: self.arm.path_to(name) for name in links}
        if not all(self.paths.values()):
            raise ValueError('MISSING_ULD_LINK')
        self.mesh = MeshDistances({k: geometry[k] for k in ('uld', *links)},
                                  [('uld', link) for link in links])

        self.half = np.asarray(self.mesh.half[1:])
        self.radii = np.zeros((len(links), len(JOINTS)))
        for i, (link, path) in enumerate(self.paths.items()):
            # For any joint angles, every vertex is at most the sum of
            # downstream translations and its local radius from this axis.
            radius = np.linalg.norm(geometry[link], axis=1).max()
            for name in reversed(path):
                if name in JOINTS:
                    self.radii[i, JOINTS.index(name)] = radius
                radius += np.linalg.norm(self.arm.joints[name]['xyz'])
        # Separate broad-phase boxes keep a robot inside the hollow ULD
        # from intersecting the bounding box of the entire static mesh.
        counts = json.loads((root/'model.json').read_bytes())['triangles_by_shape']
        sizes = [3*n for key, n in counts.items() if key.startswith('uld-')]
        if len(sizes) != 64 or sum(sizes) != len(geometry['uld']):
            raise ValueError('INCOMPLETE_ULD_INVENTORY')
        parts = np.split(geometry['uld'], np.cumsum(sizes)[:-1])
        low = np.stack([part.min(0) for part in parts])
        high = np.stack([part.max(0) for part in parts])
        self.centres, self.extents = (high+low)/2, (high-low)/2
        import newton_distance
        self.parts = [newton_distance.Tree(np.ascontiguousarray(part)) for part in parts]

    def _geometry(self, q, links):
        """World poses and conservative separation from every static part."""
        poses = np.stack([self.arm.tcp(q, self.paths[self.mesh.labels[i+1]]) for i in links])
        rotation = Rotation.from_matrix(poses[:, :3, :3]).as_matrix()
        xyz = poses[:, :3, 3]
        centres = np.einsum('ijk,ik->ij', rotation, self.mesh.centre[links+1]) + xyz
        extent = np.einsum('ijk,ik->ij', abs(rotation), self.half[links])
        delta = abs(centres[:, None]-self.centres) - extent[:, None] - self.extents
        bounds = np.linalg.norm(np.maximum(delta, 0.), axis=2)
        if not np.isfinite(bounds).all():
            raise ValueError('INVALID_ULD_DISTANCE')
        return _Geometry(links, rotation, xyz, bounds)

    def _distance(self, uld, geometry, i, cap):
        import newton_distance
        link = self.mesh.labels[geometry.links[i]+1]
        gap, p, q = newton_distance.distance(
            uld, self.mesh.objects[link], geometry.rotation[i].tolist(), geometry.xyz[i].tolist(), cap)
        if not np.isfinite(gap) or not 0 <= gap <= cap:
            raise ValueError('INVALID_ULD_DISTANCE')
        if gap < cap:
            points = np.asarray([p, q])
            expected = (2, 3, 3) if gap == 0 else (2, 3)
            if (points.shape != expected or not np.isfinite(points).all()
                    or (gap > 0 and abs(np.linalg.norm(points[0]-points[1]) - gap) > _SLACK_M)):
                raise ValueError('INVALID_ULD_WITNESS')
        return gap, p, q

    def _distances(self, geometry, best, *, certify=False):
        """Tighten all-part lower bounds and retain only measured witnesses.

        A capped query with no improvement returns the cap and empty points.
        Give the anchors some extra range to certify neighbouring samples.
        The continuous proof needs each link independently up to its threshold.
        """
        bounds = geometry.bounds
        winners = set()
        rows, parts = np.where(bounds <= best + _SLACK_M)
        for k in np.argsort(bounds[rows, parts]):
            i, j = rows[k], parts[k]
            if bounds[i, j] > best + _SLACK_M:
                break
            cap = best if certify else best + _QUERY_MARGIN_M
            gap, _, _ = self._distance(self.parts[j], geometry, i, cap)
            bounds[i, j] = gap
            if certify or gap >= cap or gap > best:
                continue
            if gap < best:
                winners.clear()
                best = gap
            winners.add(geometry.links[i])
        return bounds.min(axis=1), best, winners

    def _seed(self, qs):
        links = np.arange(len(self.paths))
        indices = np.linspace(0, len(qs)-1, min(25, len(qs)), dtype=int)
        seeds = [self._geometry(qs[i], links) for i in indices]
        best = np.inf
        for geometry in sorted(seeds, key=lambda g: g.bounds.min()):
            if geometry.bounds.min() > best + _SLACK_M or best == 0:
                break
            _, best, _ = self._distances(geometry, best)
        return best

    def check(self, trajectory, name, record):
        start = time.monotonic()
        qs = np.asarray(samples(trajectory))
        if not np.isfinite(qs).all():
            raise ValueError('INVALID_ULD_TRAJECTORY')
        # Seeds set only the upper bound. Resolve ties and the first contact
        # in controller sample order, including repeated interval endpoints.
        best = self._seed(qs)
        winner = None
        pending = np.zeros(len(self.paths), dtype=int)
        while (i := int(pending.min())) < len(qs):
            links = np.flatnonzero(pending == i)
            geometry = self._geometry(qs[i], links)
            gaps, gap, links_at_min = self._distances(geometry, best)
            if links_at_min and (winner is None or gap < best):
                best = gap
                winner = i, links_at_min
                if best == 0:
                    break

            # Each link has its own anchor. Find its next unresolved index
            # in a bounded vectorized window, even on non-monotone paths.
            end = min(len(qs), i+1 + _LOOKAHEAD)
            pending[links] = end
            if i+1 < end:
                motion = abs(qs[i+1:end] - qs[i]) @ self.radii[links].T
                unresolved = ~(gaps - motion > best + _SLACK_M)
                active = unresolved.any(axis=0)
                pending[links[active]] = i+1 + unresolved.argmax(axis=0)[active]

        if winner is None:
            raise ValueError('MISSING_ULD_WITNESS')
        index, links_at_min = winner
        if len(links_at_min) > 1:
            # The oracle prioritizes its previous winning link on an exact tie.
            closest = self._resolve_tie(qs[:index+1])
        else:
            # Multiple triangles can realize the same distance. Recover the
            # original BVH's world witness once, on the winning link only.
            link, = links_at_min
            geometry = self._geometry(qs[index], np.array([link]))
            gap, p, q = self._distance(self.mesh.objects['uld'], geometry, 0, best + _QUERY_MARGIN_M)
            if gap != best:
                raise ValueError('INCONSISTENT_ULD_WITNESS')
            if gap == 0:
                p = q = intersection_point(p, q)
            self.mesh.winner = link
            closest = dict(pair=['uld', self.mesh.labels[link+1]], gap_m=gap,
                           points=[list(p), list(q)], sample=index, q=qs[index].tolist())
        passed = closest['gap_m'] > 0
        count = len(qs) if passed else closest['sample']+1
        record('uld_path.json', json.dumps(dict(name=name, passed=passed, closest=closest,
               samples=count, elapsed_s=time.monotonic()-start), allow_nan=False).encode())
        return passed

    def _resolve_tie(self, qs):
        closest = None
        for i, q in enumerate(qs):
            hit = self.mesh.closest({link: self.arm.tcp(q, path) for link, path in self.paths.items()},
                                    path_minimum=closest)
            if closest is None or hit['gap_m'] < closest['gap_m']:
                closest = dict(hit, sample=i, q=q.tolist())
        return closest

    def _binding(self, trajectory, snapshot):
        from rosidl_runtime_py.convert import message_to_ordereddict
        if snapshot.model_hash != self.model_sha256:
            raise ValueError('ULD_MODEL_MISMATCH')
        pose = snapshot.world_from_container
        frame = np.eye(4)
        frame[:3, :3] = Rotation.from_quat(pose.quaternion_xyzw).as_matrix()
        frame[:3, 3] = pose.translation
        if not np.allclose(frame, self.frame, atol=1e-7, rtol=0):
            raise ValueError('ULD_FRAME_MISMATCH')
        return ClearanceBinding(
            # DDS alignment bytes need not round-trip identically.
            sha256(json.dumps(message_to_ordereddict(trajectory), allow_nan=False,
                              separators=(',', ':')).encode()).hexdigest(),
            sha256(snapshot.scene_cdr).hexdigest(), snapshot.scene_revision, self.model_sha256,
            sha256(frame.tobytes()).hexdigest(), self.asset_sha256, CLEARANCE_M)

    def verify(self, proof, trajectory, snapshot):
        if (type(proof) is not ClearanceProof or proof.binding != self._binding(trajectory, snapshot)
                or proof.knots < 2 or not np.isfinite(proof.expires) or time.monotonic() >= proof.expires
                or proof.knots != len(trajectory.points) or proof.intervals != proof.knots-1
                or proof.links != tuple(self.paths) or not np.isfinite(proof.lower_bound_m)
                or proof.lower_bound_m <= CLEARANCE_M):
            raise ValueError('INVALID_OR_EXPIRED_ULD_CLEARANCE')
        return True

    def prove(self, trajectory, snapshot, *, deadline, cancelled, record):
        """A measured violation rejects this view. Missing evidence is fatal."""
        start = time.monotonic()
        expires = min(start + 30., deadline)
        checked = 0
        lower = np.inf

        def live():
            if cancelled():
                raise ValueError('ULD_CLEARANCE_CANCELLED')
            if not np.isfinite(deadline) or time.monotonic() >= expires:
                raise TimeoutError('ULD_CLEARANCE_DEADLINE')

        live()
        binding = self._binding(trajectory, snapshot)
        curves = _controller_curves(trajectory)

        def inspect(q):
            nonlocal checked
            live()
            checked += 1
            geometry = self._geometry(q, np.arange(len(self.paths)))
            gaps, _, _ = self._distances(geometry, .025, certify=True)
            live()
            if not np.isfinite(gaps).all():
                raise ValueError('INVALID_ULD_DISTANCE')
            index = int(gaps.argmin())
            if gaps[index] <= CLEARANCE_M:
                from rosidl_runtime_py.convert import message_to_ordereddict
                record('explore_uld.json', json.dumps(dict(binding=asdict(binding),
                    trajectory=message_to_ordereddict(trajectory), passed=False, checked=checked,
                    q=list(q), link=tuple(self.paths)[index], minimum_m=float(gaps[index]),
                    elapsed_s=time.monotonic()-start), allow_nan=False).encode())
                raise ClearanceRefused(float(gaps[index]))
            return gaps

        # Check every knot before spending any budget on subdivision.
        # Dense optimized paths often have thousands of near-identical
        # knots. A vertex cannot move further than the sum of joint arcs
        # from the last inspected pose. Check exact geometry when in doubt.
        anchor = np.asarray(trajectory.points[0].positions)
        anchor_gaps = inspect(anchor)
        knots = [anchor_gaps]
        for point in trajectory.points[1:]:
            live()
            q = np.asarray(point.positions)
            gaps = anchor_gaps - self.radii @ abs(q-anchor)
            if gaps.min() <= CLEARANCE_M + _SLACK_M:
                anchor, anchor_gaps = q, inspect(q)
                gaps = anchor_gaps
            knots.append(gaps)

        for i, curve in enumerate(curves):
            stack = [(curve, knots[i], knots[i+1])]
            while stack:
                live()
                control, left, right = stack.pop()
                # The Bezier convex hull encloses the controller spline.
                # Arc length bounds vertex displacement, hence distance loss.
                bound = np.maximum(
                    left - self.radii @ np.max(abs(control-control[0]), axis=0),
                    right - self.radii @ np.max(abs(control-control[-1]), axis=0))
                if bound.min() > CLEARANCE_M + _SLACK_M:
                    lower = min(lower, float(bound.min()))
                    continue
                a, b = _bisect(control)
                mid = inspect(a[-1])
                stack.extend(((a, left, mid), (b, mid, right)))
        live()
        proof = ClearanceProof(binding, expires, tuple(self.paths), len(knots), len(curves), lower)
        record('explore_uld.json', json.dumps(dict(passed=True, proof=asdict(proof),
            checked=checked, elapsed_s=time.monotonic()-start), allow_nan=False).encode())
        live()
        return proof


@dataclass(frozen=True)
class ClearanceBinding:
    trajectory_sha256: str
    scene_sha256: str
    revision: str
    model_sha256: str
    transform_sha256: str
    asset_sha256: str
    clearance_m: float


@dataclass(frozen=True)
class ClearanceProof:
    binding: ClearanceBinding
    expires: float
    links: tuple
    knots: int
    intervals: int
    lower_bound_m: float


def _controller_curves(trajectory):
    """Quintic Hermite position, velocity and acceleration as Bezier controls."""
    points = trajectory.points
    if list(trajectory.joint_names) != JOINTS or len(points) < 2:
        raise ValueError('INVALID_ULD_TRAJECTORY')
    times = [p.time_from_start.sec*10**9 + p.time_from_start.nanosec for p in points]
    dt = np.diff(times)[:, None] * 1e-9
    if times[0] != 0 or np.any(dt <= 0) or any(p.time_from_start.nanosec >= 10**9 for p in points):
        raise ValueError('INVALID_ULD_TIMING')
    q, v, a = (np.array([getattr(p, name) for p in points])
               for name in ('positions', 'velocities', 'accelerations'))
    if any(row.shape != (len(points), 6) or not np.isfinite(row).all() for row in (q, v, a)):
        raise ValueError('INCOMPLETE_ULD_KNOTS')
    curves = np.stack((q[:-1], q[:-1]+v[:-1]*dt/5, q[:-1]+2*v[:-1]*dt/5+a[:-1]*dt**2/20,
                     q[1:]-2*v[1:]*dt/5+a[1:]*dt**2/20, q[1:]-v[1:]*dt/5, q[1:]), axis=1)
    if not np.isfinite(curves).all():
        raise ValueError('INVALID_ULD_SPLINE')
    return curves


def _bisect(control):
    """de Casteljau subdivision at the actual midpoint in controller time."""
    left, right = [control[0]], [control[-1]]
    while len(control) > 1:
        control = (control[:-1]+control[1:])*.5
        left.append(control[0])
        right.append(control[-1])
    return np.stack(left), np.stack(right[::-1])
