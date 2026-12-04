from placement_collection_archive import select_edges,classify,trace_links


def test_selection_is_mutually_exclusive_bounded_and_deduplicated():
    rows=[dict(box=b,selection_class='other_failure',rpc_wall_s=float(i),
        request_sha256=str(i),input_identity=str(i),rpc_id=f'{b}:{i}')
        for b in (1,2) for i in range(4)]
    selected,bins=select_edges(rows)
    assert {r['input_identity'] for r in selected}=={'2','3'}
    assert all(len(r['consumers'])==2 for r in selected)
    assert sum(b['selected'] for b in bins)==4
    assert classify(True,'OK',['a','b'],{'a':{'all_valid':True},'b':{'all_valid':False}})=='successful_dependency_of_failed_certificate'
    assert classify(False,'STATE_CHECK_CAP',[],{})=='search_timeout_or_cap'
    assert classify(True,'OK',[],{})=='successful_without_downstream_certificate'


def test_dependency_mapping_keeps_original_rpc_identity():
    trace=[('work_enqueued','w1','connect',(), 'c',[],('carry',[],5.),'key1','try1'),
        ('work_result','r1','carry','valid','OK',True,[],1.,'original:rpc'),
        ('work_dispatched','w1','r1',1,1.),
        ('work_enqueued','w2','certify',(),'c',['r1'],('certification',[],5.),'key2','try2'),
        ('work_result','r2','certification','incomplete','bad',False,[],1.,'original:cert'),
        ('work_dispatched','w2','r2',1,2.)]
    links,children=trace_links(trace)
    assert links['original:rpc']['candidate_id']=='c'
    assert children['original:rpc']==['original:cert']
