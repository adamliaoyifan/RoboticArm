from preparation_replay_metrics import decision_metrics


def test_stage_counts_do_not_turn_repeated_visits_into_unique_positions():
    trace=[['candidate_accounting',{'position_count':2,'attempted_positions':1}],
           ['bound_placement_admission','same',{'accepted':False,'reason':'volume_unknown'}],
           ['bound_placement_admission','same',{'accepted':True}],
           ['position_batch',1,{'raw':4,'positions':1}],
           ['position_batch',2,{'raw':3,'positions':1}],
           ['candidate_scheduled','same','upper',1.],
           ['candidate_accounting',{'position_count':3,'attempted_positions':1,'branch_count':1}]]
    result=decision_metrics(trace)
    assert result['admission_calls']==2
    assert result['admission_outcomes']=={'volume_unknown':1,'accepted':1}
    assert result['selected_position_visits']==2
    assert result['final_accounting']['attempted_positions']==1
    assert result['final_accounting']['position_count']==3
    assert result['native_candidate_dispatches']=={'upper':1}
    assert 'selected' not in result
