"""Retention spreads bounded native work across existing feasible proposals."""
import math
from luggage_packing.placement_solver import retain_directed_candidates


def test_each_heading_keeps_packing_preference_then_interior_then_shallow():
    rows=[]
    for heading in range(4):
        for name,x in [('deep',.45),('adjacent',.43),('interior',.01),('shallow',-.45)]:
            rows.append(dict(candidate_id=f'{heading}-{name}',heading_theta=heading*math.pi/2,
                center_container=[x,.01,.65],support_layer_z=0.,depth_m=x+.745))
    original=list(rows)
    assert retain_directed_candidates(rows,len(rows))==original
    limited=retain_directed_candidates(rows,8)
    assert [r['candidate_id'] for r in limited]==[f'{h}-deep' for h in range(4)]+[f'{h}-interior' for h in range(4)]
    extended=retain_directed_candidates(rows,12)
    assert [r['candidate_id'] for r in extended[8:]]==[f'{h}-shallow' for h in range(4)]
    assert rows==original and all(any(row is source for source in rows) for row in extended)


def test_legacy_rows_and_small_budget_keep_preferred_order_without_inventing_heading():
    rows=[dict(candidate_id=str(i),heading_theta=i*math.pi/2,depth_m=1.) for i in range(4)]
    assert retain_directed_candidates(rows,2)==rows[:2]
    assert retain_directed_candidates(rows,20)==rows


def test_diversity_membership_never_promotes_shallow_fallback_before_deeper_retained_row():
    # Preferred rows for later headings are shallower than the first heading's
    # interior alternative. Reservation order must not become execution order.
    rows = [dict(candidate_id=str(i), heading_theta=heading*math.pi/2,
        center_container=[x,0.,.2], support_layer_z=layer, depth_m=depth)
        for i,(heading,x,layer,depth) in enumerate([
            (0,.45,0.,1.4), (0,.01,0.,1.1), (0,-.45,0.,.2),
            (1,.01,0.,.8), (1,-.45,0.,.1),
            (2,.01,.2,1.4), (2,-.45,.2,.2)])]
    kept = retain_directed_candidates(rows, 5)
    priorities = [(r['support_layer_z'], -r['depth_m']) for r in kept]
    assert priorities == sorted(priorities)
    assert {r['heading_theta'] for r in kept} == {0., math.pi/2, math.pi}


def test_central_stack_cannot_displace_interior_floor_fallback():
    rows=[]
    for heading in range(4):
        for name,x,y,layer in [('deep',.45,.3,0.),('floor-interior',.01,.3,0.),
                                ('stack-central',.01,.01,.25)]:
            rows.append(dict(candidate_id=f'{heading}-{name}',heading_theta=heading*math.pi/2,
                center_container=[x,y,.65+layer],support_layer_z=layer,depth_m=x+.745))
    selected=retain_directed_candidates(rows,8)
    assert [row['candidate_id'] for row in selected]==[
        f'{heading}-{name}' for name in ('deep','floor-interior') for heading in range(4)]
    assert all(row['support_layer_z']==0. for row in selected)


def test_clearance_hint_selects_fallback_membership_without_reordering_deep_priority():
    rows=[];hints={}
    for heading in range(4):
        for name,x,blocked in [('deep',.45,True),('near-obstacle',.01,True),('clear',.15,False)]:
            row=dict(candidate_id=f'{heading}-{name}',heading_theta=heading*math.pi/2,
                center_container=[x,.01,.65],support_layer_z=0.,depth_m=x+.745)
            rows.append(row);hints[row['candidate_id']]=(False,blocked)
    selected=retain_directed_candidates(rows,8,clearance_hints=hints)
    assert [row['candidate_id'] for row in selected]==[
        f'{heading}-{name}' for name in ('deep','clear') for heading in range(4)]
    assert all(any(row is source for source in rows) for row in selected)
