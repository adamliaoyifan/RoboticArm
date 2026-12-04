from placement_collection_archive import trace_links


def test_cache_consumer_does_not_relabel_original_rpc_producer():
    trace=[['work_enqueued','a','carry',[],'candidate-a',['dep-a'],None,'witness','attempt'],
           ['work_enqueued','b','carry',[],'candidate-b',['dep-b'],None,'witness','attempt'],
           ['work_dispatched','a','result',1,1.],
           ['work_result','result','carry','valid','OK',True,[],.1,'original-rpc'],
           ['work_dispatched','b','result',0,2.]]
    links,_=trace_links(trace)
    assert links['original-rpc']['work_id']=='a'
    assert links['original-rpc']['candidate_id']=='candidate-a'
    assert links['original-rpc']['consumer_work_ids']==['a','b']
    assert links['original-rpc']['dependencies']==['dep-a']
