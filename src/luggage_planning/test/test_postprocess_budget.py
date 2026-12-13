from luggage_planning.trajectory_postprocess.bounded import PostprocessBudget


def run(*, solve=1.,verify=1.,cert=True,valid=True,cancel=False,remaining=15.,duration=20.):
    clock=[0.];budget=PostprocessBudget(15.,clock=lambda:clock[0]);budget.remaining_s=remaining
    def generate(deadline):clock[0]+=solve;return 'new'
    def certify(value,deadline):clock[0]+=verify;return 'new-cert' if cert else None
    result=budget.improve('old','old-cert',original_duration_s=30.,per_call_s=15.,generation_s=10.,
        deadline=100.,cancelled=lambda:cancel,current=lambda:valid,generate=generate,
        certify=certify,duration=lambda value:duration)
    return result,budget


def test_adopt_only_certified_net_gain():
    result,budget=run()
    assert result.adopted and result.trajectory=='new' and result.certificate=='new-cert'
    assert budget.remaining_s==13.


def test_failure_preserves_certified_incumbent_and_charges_time():
    result,budget=run(cert=False)
    assert not result.adopted and result.trajectory=='old' and result.certificate=='old-cert'
    assert result.reason=='CERTIFICATION_REJECTED' and budget.remaining_s==13.


def test_late_generation_not_adopted():
    result,budget=run(solve=11.)
    assert result.reason=='GENERATION_DEADLINE' and result.trajectory=='old'
    assert budget.remaining_s==4.


def test_late_certification_not_adopted():
    result,budget=run(solve=9.,verify=7.)
    assert result.reason=='CERTIFICATION_DEADLINE' and not result.adopted
    assert budget.remaining_s==0.


def test_bad_identity_and_cancellation_never_fallback():
    for options in ({'valid':False},{'cancel':True}):
        result,_=run(**options)
        assert result.trajectory is None and result.certificate is None


def test_short_remaining_budget_does_not_dispatch():
    result,budget=run(remaining=4.)
    assert not result.attempted and result.reason=='INSUFFICIENT_BUDGET'
    assert budget.remaining_s==4.


def test_optimization_overhead_can_erase_motion_gain():
    result,_=run(solve=5.,verify=4.,duration=22.)
    assert result.reason=='NO_NET_GAIN' and result.trajectory=='old'


def test_scene_change_during_certification_invalidates_both():
    clock=[0.];current=[True];budget=PostprocessBudget(15.,clock=lambda:clock[0])
    def certify(*args):current[0]=False;return 'new-cert'
    result=budget.improve('old','old-cert',original_duration_s=30.,per_call_s=15.,generation_s=10.,
        deadline=100.,cancelled=lambda:False,current=lambda:current[0],generate=lambda deadline:'new',
        certify=certify,duration=lambda value:20.)
    assert result.trajectory is None and not result.adopted


def test_final_identity_read_cost_counts_against_net_gain():
    clock=[0.];calls=[0]
    def current():
        calls[0]+=1
        if calls[0]==3:clock[0]+=11.
        return True
    budget=PostprocessBudget(15.,clock=lambda:clock[0])
    result=budget.improve('old','old-cert',original_duration_s=30.,per_call_s=15.,generation_s=10.,
        deadline=100.,cancelled=lambda:False,current=current,generate=lambda limit:'new',
        certify=lambda value,limit:'new-cert',duration=lambda value:20.)
    # Final current-source read is a part of preparation overhead, too.
    assert not result.adopted and result.reason=='NO_NET_GAIN'
    assert result.elapsed_s==11. and budget.remaining_s==4.


def test_duration_conversion_is_charged_once_and_not_repeated_after_net_check():
    clock=[0.];reads=[]
    budget=PostprocessBudget(15.,clock=lambda:clock[0])
    def duration(value):
        reads.append(value);clock[0]+=3.;return 28.
    result=budget.improve('old','old-cert',original_duration_s=30.,per_call_s=15.,generation_s=10.,
        deadline=100.,cancelled=lambda:False,current=lambda:True,generate=lambda limit:'new',
        certify=lambda value,limit:'new-cert',duration=duration)
    assert reads==['new']
    assert result.reason=='NO_NET_GAIN' and not result.adopted
    assert result.elapsed_s==3. and budget.remaining_s==12.


def test_successful_duration_conversion_included_once_in_receipt():
    clock=[0.];reads=[]
    budget=PostprocessBudget(15.,clock=lambda:clock[0])
    def duration(value):
        reads.append(value);clock[0]+=1.;return 20.
    result=budget.improve('old','old-cert',original_duration_s=30.,per_call_s=15.,generation_s=10.,
        deadline=100.,cancelled=lambda:False,current=lambda:True,generate=lambda limit:'new',
        certify=lambda value,limit:'new-cert',duration=duration)
    assert result.adopted and reads==['new']
    assert result.elapsed_s==1. and budget.remaining_s==14.


def test_observation_freshness_does_not_consume_generation_window():
    clock = [0.]
    calls = []
    budget = PostprocessBudget(5., clock=lambda: clock[0])
    def current():
        clock[0] += 1.1
        return True
    def generate(limit):
        calls.append((clock[0], limit))
        clock[0] += .1
        return 'new'
    result = budget.improve('old', 'cert', original_duration_s=30.,
        per_call_s=2., generation_s=1., deadline=100., cancelled=lambda:False,
        current=current, generate=generate, certify=lambda *_:'new-cert',
        duration=lambda _:10., generation_after_current=True)
    assert calls == [(1.1, 2.1)]
    # Final freshness is still charged: no adoption beyond the call window.
    assert result.reason == 'CERTIFICATION_DEADLINE'
    assert not result.adopted and result.trajectory == 'old'
    assert abs(budget.remaining_s - (5. - result.elapsed_s)) < 1e-12


def test_observation_freshness_cannot_extend_shared_or_global_budget():
    for deadline in (2., 100.):
        clock = [0.]
        budget = PostprocessBudget(3., clock=lambda:clock[0])
        def current():
            clock[0] += 1.1
            return True
        result = budget.improve('old', 'cert', original_duration_s=30.,
            per_call_s=2., generation_s=1., deadline=deadline,
            cancelled=lambda:False, current=current,
            generate=lambda _: (_ for _ in ()).throw(AssertionError('must not dispatch')),
            certify=lambda *_:None, duration=lambda _:10., generation_after_current=True)
        assert not result.attempted and not result.adopted


def test_observation_worker_can_be_adopted_after_slow_initial_freshness():
    clock, reads, dispatch = [0.], [0], []
    budget = PostprocessBudget(5., clock=lambda:clock[0])
    def current():
        reads[0] += 1
        clock[0] += 1.1 if reads[0] == 1 else .1
        return True
    def generate(limit):
        dispatch.append(limit)
        clock[0] += .1
        return 'new'
    result = budget.improve('old','cert', original_duration_s=30.,
        per_call_s=2., generation_s=1., deadline=100., cancelled=lambda:False,
        current=current, generate=generate, certify=lambda *_:'new-cert',
        duration=lambda _:10., generation_after_current=True)
    assert dispatch == [2.1] and result.adopted
    assert abs(result.elapsed_s - 1.4) < 1e-12
