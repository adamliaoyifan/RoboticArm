"""Replay the measured branches through both automatic selection policies."""
from dataclasses import dataclass
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace


@dataclass(frozen=True)
class RecordedWindow:
    key: str
    headings_deg: tuple
    depth_up: bool = False

    @property
    def window(self):
        return self


def load_policy(root):
    path = Path(root)/'src/luggage_planning/luggage_planning/joint_operation/study_search.py'
    spec = importlib.util.spec_from_file_location(
        'luggage_planning.joint_operation.replayed_study_search', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.compare


def certified_legs(trace):
    ready, = [i for i, entry in enumerate(trace)
              if entry[0].startswith('study:') and entry[1] == 'PLAN_READY']
    return next(entry[1] for entry in reversed(trace[:ready]) if entry[0] == 'timed_legs')


def replay(folder, reference, summary):
    rows = json.loads((folder/'targets.json').read_bytes())['rows']
    headings = {}
    for row in rows:
        if not row['depth_up']:
            headings.setdefault(row['key'], []).append(row['display']['heading'])
    ranked = [RecordedWindow(key, tuple(pair)) for key, pair in headings.items()]
    by_key = {window.key: window for window in ranked}
    assert all(len(w.headings_deg) == 2 and w.headings_deg[1] == w.headings_deg[0]+180 for w in ranked)

    def key(window):
        return f"c{window['x']:03}_{window['y']:03}_f{window['angle']//90}_h0"

    short = json.loads((folder/'shortlist.json').read_bytes())
    assert not any(item['window']['depth_up'] for item in short)
    study = SimpleNamespace(ranked=ranked, shortlist=[by_key[key(s['window'])] for s in short],
                            truncated=len(short) < len(ranked))
    attempts = list(map(json.loads, (folder/'attempts.jsonl').read_text().splitlines()))
    valid = []
    workload = []
    for a in attempts:
        target = a['target']
        window = target['proposal']['window']
        assert not window['depth_up']
        workload.append([target['rank'], key(window), target['heading']])
        if a['reason'] == 'STUDY_CANDIDATE':
            legs = certified_legs(a['trace'])
            assert len(legs) == 6 and all(duration > 0 for _, _, duration in legs)
            valid.append((target['rank'], sum(leg[2] for leg in legs), target['heading'], key(window)))
    assert len({(rank, heading) for rank, _, heading, _ in valid}) == len(valid)
    rank, duration, heading, winner = min(valid)
    assert (winner, heading) == (summary['window_key'], summary['heading'])
    recommended, = [row for row in rows if row['display']['id'] == summary['recommended_id']]
    assert (recommended['key'], recommended['display']['heading']) == (winner, heading)

    for compare in (load_policy(reference), load_policy(Path(__file__).resolve().parents[5])):
        pending = iter(attempts)

        def attempt(target):
            a = next(pending)
            actual = a['target']
            assert (target.rank, target.heading, target.proposal.key) == (
                actual['rank'], actual['heading'], key(actual['proposal']['window']))
            if a['reason'] != 'STUDY_CANDIDATE':
                return None, a['reason']
            trace = certified_legs(a['trace'])
            plan = SimpleNamespace(legs=[SimpleNamespace(knots=[
                SimpleNamespace(time_from_start_ns=ns)]) for _, _, ns in trace])
            return (plan, SimpleNamespace(candidate_id=target.proposal.key)), a['reason']

        report = {}
        selected, _, _ = compare(study, attempt, report, lambda: False)
        assert not list(pending) and report['comparison_complete']
        assert report['directions'] == summary['directions']
        assert (selected.rank, selected.proposal.key, selected.heading) == (rank, winner, heading)
    return dict(workload=workload, verified=valid, winner=winner, heading=heading, duration_ns=duration)
