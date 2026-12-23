"""The observer/decision process receives returns and the current measurement only."""
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.phases import PLACE_RELEASE_GAP_M
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.joint_operation.placement_frontier import FrontierRanking
from luggage_planning.joint_operation.position_batches import placement_position_key
from luggage_planning.joint_operation.position_ranking import (
    PositionObservation, PositionRankingWindow, RankedPosition, RankingBudget)
from luggage_planning.joint_operation.priority_placement import PriorityRanking
from luggage_planning.joint_operation.ranker_client import features
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.requests import _placement_surface

from ..sensors.observer.capture import capture
from ..sensors.render import Frame


def candidates(ranking, dimensions):
    """Bounded synthetic proposal lattice, including measured upper surfaces."""
    for x in (-.45, -.38, -.34, -.28, -.18, -.08, .04, .17, .29, .40):
        for y in (-.54, -.48, -.36, -.2, -.06, .0, .08, .12, .18):
            i, j = np.floor((np.array([x, y])-ranking.origin)/ranking.resolution).astype(int)
            z = ranking.hull.floor_z + dimensions[2]/2
            yield Transform((x, y, z), (0., 0., 0., 1.))
            height = float(ranking.heights[i, j])
            if ranking.states[i, j] != 'unknown' and height > 0.:
                yield Transform((x, y, z + height), (0., 0., 0., 1.))


def observe(context, scene, req, ranker, *, ray_store=None):
    path = Path(req['returns'])
    if hashlib.sha256(path.read_bytes()).hexdigest() != req['sha256']:
        raise ValueError('RETURNS_DIGEST')
    with np.load(path, allow_pickle=False) as data:
        frames = [Frame(int(data[f't{i}']), tuple(data[f'o{i}']), data[f'p{i}'], data[f's{i}'])
                  for i in range(3)]
    if frames[0].stamp_ns <= req['after_ns']:
        raise ValueError('STALE_OBSERVATION')
    *_, snapshot = capture(context, frames, path.parent/'observer', ray_store=ray_store)
    source = snapshot.source
    if (source.last_integrated_stamp_ns != frames[-1].stamp_ns or source.observed_revision != 3
            or snapshot.volume.cargo_geometry_json):
        raise ValueError('NO_FRESH_OBSERVATION')
    dims = tuple(req['dimensions'])
    view = dict(stamp_ns=frames[-1].stamp_ns, map_sha256=source.content_sha256,
                scan_sha256=req['sha256'], generation=req['generation'])
    if not dims:
        return dict(view=view, window=None, order=[])
    world = scene['world_from_container']
    transform = Transform(tuple(world['translation']), tuple(world['quaternion_xyzw']))
    tool = freeze_geometry(dims, (0., 0., dims[2]/2), (1., 0., 0., 0.),
                           load_attachment_geometry_policy())
    gate = BoundPlacementAdmission(snapshot.surface, snapshot.volume, transform,
                                   release_gap_m=PLACE_RELEASE_GAP_M, replay_store=path.parent/'admission')
    cls = PriorityRanking if req['placement_policy'] == 'priority' else FrontierRanking
    ranking = cls(dims, _placement_surface(snapshot.surface)[0])
    rows, verdicts = [], []
    for index, pose in enumerate(candidates(ranking, dims)):
        key = placement_position_key(pose, (source.content_sha256,))
        pid = input_key('placement-position-v1', key)
        detail = gate.check(tool, pose, candidate_id=pid)
        verdicts.append(dict(id=pid, accepted=bool(detail['accepted']), reason=detail['reason'],
                             replay=detail['replay_sha256']))
        if not detail['accepted']:
            continue
        placement = SimpleNamespace(container_from_box=pose)
        score = (ranking.evaluate(placement, tool, gate)[0] if cls is PriorityRanking
                 else ranking.key(placement, index))
        score = tuple(v.item() if isinstance(v, np.generic) else v for v in score)
        rows.append(RankedPosition(pid, key, score, index, 'upper' if score[0] else 'floor', (pid,)))
    rows.sort(key=lambda row: (row.score, row.position_id))
    observation = PositionObservation(geometry_hash=scene['geometry_descriptor']['geometry_hash'],
        snapshot_id=source.content_sha256, observation_id=req['sha256'], observation_stamp_ns=view['stamp_ns'],
        map_revision=source.map_revision, generation=req['generation'], box_wdh=dims, search_mode='batched',
        placement_policy=req['placement_policy'])
    budget = RankingBudget(1, len(verdicts), 0., False, 0, (), (), (), False,
                           any(row.layer == 'upper' for row in rows), 0.)
    window = PositionRankingWindow(req['sha256'], 0, 0., observation, tuple(rows), budget, len(verdicts), True)
    order = ranker.rank_replay(window) if ranker and rows else window.native_order
    evidence = dict(window=asdict(window), window_sha256=window.window_sha256, admission=verdicts,
                    decision=ranker.last_decision if ranker and rows else None, order=order)
    (path.parent/'decision.json').write_text(json.dumps(evidence, allow_nan=False))
    public = dict(ids=window.native_order, features=[features(r) for r in rows], valid=[True]*len(rows))
    return dict(view=view, window=public, order=order, gap=PLACE_RELEASE_GAP_M)
