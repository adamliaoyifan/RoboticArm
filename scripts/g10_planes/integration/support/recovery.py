"""Preparation only. A successful return transfers one sealed route to feedback."""
from dataclasses import asdict, dataclass, field
from math import degrees
from time import monotonic

from luggage_description.placement_rotation import placement_rotation
from luggage_mapping.source import source_lifecycle_progress
from luggage_planning.placement_prior.contracts import Transform

from .workload import AUTO

# The S0 comparison had up to 324 ms of native cancellation and response time.
# Reserve half a second inside both hard limits. No new solve may consume it.
CANCEL_S = .5


@dataclass(frozen=True)
class Gap:
    xyz: tuple
    instance: str
    station: str
    kind: str = 'support'


def support_gap(verdict, volume, evidence, footprint, station):
    """Only the single missing contact cell visible to the reserved observer is repairable."""
    if set(verdict['reasons']) != {'unknown_height', 'support_missing'}:
        return None
    rows = verdict['support']['scenarios']
    if len(rows) != 1 or rows[0]['rejection_reasons'] or rows[0]['interference_xy_container']:
        return None
    missing = rows[0]['missing_xy_container']
    if len(missing) != 1:
        return None
    a,b,c,d = missing[0]
    if rows[0]['support_ratio']+(c-a)*(d-b)/(footprint[0]*footprint[1]) < .60:
        return None
    ox,oy,oz = volume.origin_container
    pitch = volume.resolution_m
    x, y = int(((a+c)/2-ox)/pitch), int(((b+d)/2-oy)/pitch)
    matches = [l for l in evidence.layers if (l.x,l.y) == (x,y)]
    if len(matches) != 1:
        return None
    layer, = matches
    if (not layer.instance_id or layer.latest_conflict or layer.qualified or
            any(h.view_id == station and h.eligible for h in layer.hits)):
        return None
    return Gap((x, y, int((layer.z_container-oz)/pitch)), layer.instance_id, station)


def _voxel(volume, xyz):
    nx,ny,nz = volume.dimensions_xyz
    x,y,z = xyz
    if not (0 <= x < nx and 0 <= y < ny and 0 <= z < nz):
        raise ValueError('INVALID_GAP')
    index = x+nx*(y+ny*z)
    return volume.states[index], volume.evidence_sources[index]


def tool_gap(verdict, volume, xyz, station):
    """A single missing tool voxel is eligible only after all preceding checks pass."""
    if (not verdict['eligible'] or verdict['reasons'] or not station
            or _voxel(volume, xyz) != (0,0)):
        return None
    return Gap(xyz, '', station, 'tool')


def _through(hit, volume, xyz):
    # Positive-length intersection with the open ray before its first measured return.
    lo, hi = 0., 1.
    step = volume.resolution_m
    for a,b,x0,i in zip(hit.origin_container, hit.point_container, volume.origin_container, xyz):
        left = x0 + i*step
        if a == b:
            if not left < a < left+step:
                return False
            continue
        t0, t1 = sorted(((left-a)/(b-a), (left+step-a)/(b-a)))
        lo, hi = max(lo,t0), min(hi,t1)
    return lo < hi


def gained(before, after, gap):
    old, previous, frames = before
    new, current, updated = after
    a, b = old.source, new.source
    if (not source_lifecycle_progress(a,b)
            or not previous.current(old, previous.calibration_digest)
            or b.observed_revision != a.observed_revision+1 or b.map_revision <= a.map_revision
            or b.last_integrated_stamp_ns <= a.last_integrated_stamp_ns
            or not current.current(new, previous.calibration_digest)
            or len(updated) != len(frames)+1 or tuple(updated[:-1]) != tuple(frames)
            or updated[-1]['observation_id'] in {f['observation_id'] for f in frames}
            or updated[-1]['stamp_ns'] != b.last_integrated_stamp_ns):
        raise ValueError('INVALID_INCREMENT')
    if any(f['points_m'] == updated[-1]['points_m'] and
           f['transform']['translation'] == updated[-1]['transform']['translation'] for f in frames):
        return False
    if gap.kind == 'tool':
        return (_voxel(old.volume, gap.xyz) == (0,0) and _voxel(new.volume, gap.xyz) == (1,1)
                and any(h.view_id == gap.station and h.eligible
                        and h.observation_id == updated[-1]['observation_id']
                        and h.frame_stamp_ns == b.last_integrated_stamp_ns
                        and _through(h, new.volume, gap.xyz) for l in current.layers for h in l.hits))
    x,y,z = gap.xyz
    layers = [l for l in current.layers if (l.x,l.y) == (x,y)]
    if len(layers) != 1:
        return False
    layer, = layers
    if layer.instance_id != gap.instance:
        raise ValueError('INSTANCE_CHANGED')
    top = new.volume.origin_container[2]+(z+1)*new.volume.resolution_m
    if layer.raw_high_z_container > top:
        raise ValueError('HIGH_RETURN')
    return (layer.qualified and layer.latest_conflict is None
            and any(h.view_id == gap.station and h.eligible and h.instance_id == gap.instance
                    and h.observation_id == updated[-1]['observation_id']
                    and h.frame_stamp_ns == b.last_integrated_stamp_ns for h in layer.hits))


@dataclass(frozen=True)
class Offer:
    target: Transform
    reasons: tuple = ()
    gap: Gap | None = None


@dataclass
class Search:
    direction: tuple = AUTO
    manual: Transform | None = None
    clock: object = monotonic
    attempts: list = field(default_factory=list, init=False)
    calls: int = field(default=0, init=False)
    solve_s: float = field(default=0., init=False)
    scan_s: float = field(default=0., init=False)
    result: str = field(default='new', init=False)

    def _fixed(self, offer):
        target = offer.target
        rotation = placement_rotation(target.quaternion_xyzw)
        if self.manual is not None and target != self.manual:
            return False
        if self.direction == AUTO:
            return not rotation.depth_up
        return (rotation.pose_id, round(degrees(rotation.yaw))%360) == self.direction

    def run(self, view, catalog, solve, reserve=None):
        if self.result != 'new':
            raise ValueError('REQUEST_CONSUMED')
        self.result = 'searching'
        self.start = self.clock()
        self.deadline = self.start+35.
        try:
            while True:
                gap = None
                seen = set()
                for offer in catalog(view):
                    if not self._fixed(offer) or offer.target in seen:
                        continue
                    if len(self.attempts) >= 8:
                        self.result = 'CANDIDATE_LIMIT'
                        return None
                    seen.add(offer.target)
                    now = self.clock()
                    if now >= self.deadline or self.solve_s >= 30:
                        self.result = 'PREPARATION_BUDGET_EXHAUSTED'
                        return None
                    trace = dict(target=asdict(offer.target), generation=self.calls,
                                 reasons=offer.reasons, motion='not_evaluated')
                    self.attempts.append(trace)
                    if offer.reasons:
                        if offer.gap and set(offer.reasons) <= {
                                'unknown_height', 'support_missing', 'unknown_tool_clearance'}:
                            trace['gap'] = asdict(offer.gap)
                            gap = gap or offer.gap
                        continue
                    cutoff = min(self.deadline, now+30.-self.solve_s)-CANCEL_S
                    if now >= cutoff:
                        self.result = 'PREPARATION_BUDGET_EXHAUSTED'
                        return None
                    outcome = solve(view, offer.target, cutoff, trace)
                    elapsed = self.clock()-now
                    self.solve_s += elapsed
                    trace.update(elapsed_s=elapsed, motion='certified' if outcome else 'refused')
                    if self.clock() > cutoff:
                        self.result = 'PREPARATION_BUDGET_EXHAUSTED'
                        return None
                    if outcome:
                        self.result = 'prepared'
                        return outcome
                if self.clock() >= self.deadline:
                    self.result = 'PREPARATION_BUDGET_EXHAUSTED'
                    return None
                if not gap or self.calls or not reserve:
                    self.result = 'UNOBSERVABLE' if gap else 'CANDIDATES_EXHAUSTED'
                    return None
                if len(self.attempts) >= 8:
                    self.result = 'CANDIDATE_LIMIT'
                    return None
                start = self.clock()
                if self.deadline-start < 20.:
                    self.result = 'INSUFFICIENT_SCAN_BUDGET'
                    return None
                self.calls += 1
                try:
                    next_view = reserve(gap)
                finally:
                    self.scan_s = self.clock()-start
                if self.scan_s > 20.:
                    self.result = 'SCAN_TIMEOUT'
                    return None
                if not gained(view, next_view, gap):
                    self.result = 'NO_TARGET_GAIN'
                    return None
                view = next_view
        except TimeoutError:
            self.result = 'SCAN_TIMEOUT'
        except ValueError as error:
            self.result = 'INVALIDATED:'+str(error)
        return None
