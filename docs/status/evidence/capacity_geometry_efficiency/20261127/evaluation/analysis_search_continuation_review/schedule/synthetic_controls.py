"""Pure fake-clock controls over the frozen, unmodified SearchSchedule class.

This is a design experiment, not product wiring or terminal-case replay. The
external phase driver invokes existing private scheduling ports to isolate a
handoff invariant; it deliberately implements no planner, contact or native work.
"""
import hashlib
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

BASE = Path('/tmp/elfin-capacity-geometry-20261127')
SOURCE = BASE / 'src/luggage_planning/luggage_planning/joint_operation/search_schedule.py'
SPEC = importlib.util.spec_from_file_location('frozen_schedule', SOURCE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
SearchSchedule = MODULE.SearchSchedule


def run_case(name, *, external_window=None, naive_window=None, upper_count=10000,
             upper_native=False, cancel_at_window=False, improvement=False,
             floor_count=100, resume_upper_after_floor=False):
    now = [0.0]
    cancelled = [False]
    trace, events, emitted, closed = [], [], [], []
    schedule = SearchSchedule(began=0., planning_deadline=1200., clock=lambda:now[0],
                              cancelled=lambda:cancelled[0], trace=trace)
    schedule.configure(slots=32, native=64, branches=32, upper_present=True)
    upper_started = None
    def stream(layer, count):
        try:
            for index in range(count):
                emitted.append((layer, index))
                yield layer, index
        finally:
            closed.append(layer)
    floor_source, upper_source = stream('floor', floor_count), stream('upper', upper_count)

    def experimental_phase_control():
        # Existing production primitives, separately driven to test reset/pause.
        # No method is monkey-patched or copied into a product source tree.
        floor = schedule._regional_candidates((floor_source,))
        upper = schedule._regional_candidates((upper_source,))
        schedule.region_count = 2
        schedule.floor_search_incomplete = True
        schedule.active_deadline = schedule.floor_deadline
        try:
            exhausted = yield from schedule._phase(floor, 'floor')
            schedule.floor_search_incomplete = not exhausted or schedule.floor_work_limited
            if cancelled[0] or now[0] >= schedule.deadline or schedule.improvement_done():
                return
            schedule.active_deadline = min(schedule.deadline, now[0] + external_window)
            yield from schedule._phase(upper, 'upper')
            if cancel_at_window:
                cancelled[0] = True
            # This reset is the invariant being tested; without it stopped()
            # still sees the expired upper-phase deadline and blocks resume.
            schedule.active_deadline = schedule.deadline
            if schedule.floor_search_incomplete and not schedule.stopped():
                floor_exhausted = yield from schedule._phase(floor, 'floor_continuation')
                if resume_upper_after_floor and floor_exhausted and not schedule.stopped():
                    yield from schedule._phase(upper, 'upper_continuation')
        finally:
            floor.close()
            upper.close()

    work = (experimental_phase_control() if external_window is not None else
            schedule.candidates((floor_source,), (upper_source,)))
    try:
        for layer, index in work:
            if layer == 'upper' and upper_started is None:
                upper_started = now[0]
                if naive_window is not None:
                    schedule.active_deadline = min(schedule.deadline, now[0] + naive_window)
                if improvement:
                    schedule.begin_improvement()
            before = dict(schedule.used)
            admitted = layer == 'floor' or upper_native
            if admitted:
                pose = SimpleNamespace(translation=(float(index // 2), float(layer == 'upper'), 0.),
                                       quaternion_xyzw=(0., 0., 0., 1.))
                assert schedule.admit_pose(pose)
                assert schedule.take('native')
                for _ in range(2):
                    if not schedule.take('branches'):
                        break
            cost = 15. if layer == 'floor' else 3.
            # These are cooperative fake work units. Real non-cooperative calls
            # can overrun a deadline and are explicitly outside this control.
            now[0] = min(now[0] + cost, schedule.active_deadline, schedule.improvement_deadline)
            events.append(dict(phase=schedule.phase, candidate=[layer,index],
                               fake_time=now[0], before=before, after=dict(schedule.used)))
    finally:
        work.close()
    assert all(schedule.used[k] <= schedule.limits[k] for k in schedule.limits)
    assert all(all(b['after'][k] <= a['after'][k] for k in schedule.limits)
               for b,a in zip(events,events[1:]))
    assert len(emitted) == len(set(emitted)), 'source restarted or duplicated'
    assert sorted(closed) == ['floor','upper']
    return dict(name=name, mode='external existing-phase control' if external_window is not None
                else 'actual SearchSchedule.candidates', fake_elapsed_s=now[0],
                upper_started_s=upper_started, upper_window_s=external_window or naive_window,
                upper_count=sum(e['candidate'][0]=='upper' for e in events),
                floor_count=sum(e['candidate'][0]=='floor' for e in events),
                continuation_candidates=[e['candidate'] for e in events if e['phase']=='floor_continuation'],
                phases=[row for row in trace if row[0]=='search_phase'],
                consumed=dict(schedule.used), limits=dict(schedule.limits),
                cancelled=cancelled[0], improvement_done=schedule.improvement_done(),
                source_unique_count=len(emitted), closed_sources=closed, events=events)


def retained_pending_candidate_control():
    now = [0.]
    trace, closed = [], []
    schedule = SearchSchedule(began=0., planning_deadline=100., clock=lambda:now[0],
                              cancelled=lambda:False, trace=trace)
    schedule.configure(slots=32, native=64, branches=32, upper_present=True)
    token = object()
    def floor():
        try:
            now[0] = 81.
            yield token  # completed after floor's 80s boundary; retain exact object
        finally:
            closed.append('floor')
    result = list(schedule.candidates((floor(),), (iter(('upper',)),)))
    assert result[0] == 'upper' and result[1] is token and len(result)==2
    assert closed == ['floor']
    return dict(name='candidate-produced-at-expired-floor-boundary', exact_object_retained=True,
                order=['upper','original_pending_floor_object'], consumed=dict(schedule.used), trace=trace)


def main():
    cases = [
        run_case('unbounded-upper-rejects'),
        run_case('actual-upper-exhaustion', upper_count=8),
        run_case('deadline-shrink-without-reset', naive_window=240.),
        run_case('finite-upper-window-with-reset', external_window=240.),
        run_case('upper-consumes-global-branches', external_window=240., upper_native=True),
        run_case('cancel-at-upper-boundary', external_window=240., cancel_at_window=True),
        run_case('incumbent-improvement-deadline', external_window=900., improvement=True),
        run_case('floor-exhausts-upper-tail-dropped', external_window=240., floor_count=14),
        run_case('floor-exhausts-upper-tail-retained', external_window=240., floor_count=14,
                 resume_upper_after_floor=True),
    ]
    by_name = {case['name']:case for case in cases}
    assert not by_name['unbounded-upper-rejects']['continuation_candidates']
    assert by_name['unbounded-upper-rejects']['consumed'] == dict(slots=7,native=13,branches=25)
    assert not by_name['deadline-shrink-without-reset']['continuation_candidates']
    for name in ('actual-upper-exhaustion','finite-upper-window-with-reset'):
        assert by_name[name]['continuation_candidates'] == [['floor',i] for i in range(13,17)]
        assert by_name[name]['consumed'] == dict(slots=9,native=17,branches=32)
    for name in ('upper-consumes-global-branches','cancel-at-upper-boundary','incumbent-improvement-deadline'):
        assert not by_name[name]['continuation_candidates']
    assert by_name['upper-consumes-global-branches']['consumed']['branches']==32
    dropped = by_name['floor-exhausts-upper-tail-dropped']
    retained = by_name['floor-exhausts-upper-tail-retained']
    assert dropped['fake_elapsed_s']==450. and dropped['upper_count']==80
    assert retained['fake_elapsed_s']==1200. and retained['upper_count']==330
    assert dropped['consumed']==retained['consumed']==dict(slots=7,native=14,branches=27)
    assert [e['candidate'][1] for e in retained['events'] if e['phase']=='upper_continuation'][0]==80
    result = dict(schema='schedule-design-controls-v1', controls_passed=10,
                  source=str(SOURCE), source_sha256=hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
                  scope='fake-clock schedule control only; no terminal replay, ROS, native, simulation or product edits',
                  synthetic_workload=dict(planning_s=1200, floor_candidate_cost_s=15,
                                          upper_candidate_cost_s=3, max_branch_charges_per_native_candidate=2,
                                          initial_floor_candidates=13, finite_upper_window_s=240),
                  cases=cases, pending_candidate_control=retained_pending_candidate_control())
    output=Path(__file__).with_name('synthetic_results.json')
    output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(controls_passed=result['controls_passed'],
        cases=[{k:v for k,v in c.items() if k not in ('events','phases','closed_sources')} for c in cases]),indent=2))

if __name__=='__main__':
    main()
