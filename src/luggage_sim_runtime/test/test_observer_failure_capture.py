"""Replay retained blocks and exercise time/memory/disk bounds."""
import gzip
import json
import luggage_sim_runtime.observer_failure_capture as module


def test_pretrigger_window_static_transforms_and_live_replay(tmp_path):
    now = [0.]
    capture = module.ObserverFailureCapture(tmp_path/'capture',window_s=10.,clock=lambda:now[0])
    capture.add('/tf_static','TF',b'camera',persistent='camera')
    capture.add('/tf_static','TF',b'lidar',persistent='lidar')
    capture.add('/points','PC',b'old')
    now[0] = 12.
    capture.add('/points','PC',b'new')
    capture.trigger()
    capture.add('/receipt','Receipt',b'current')
    capture.close()
    capture.add('/receipt','Receipt',b'after_close')
    rows = [json.loads(line) for line in (capture.folder/'index.jsonl').read_text().splitlines()]
    data = (capture.folder/'cdr.gzblocks').read_bytes()
    replay = [gzip.decompress(data[r['offset']:r['offset']+r['stored_bytes']]) for r in rows]
    assert replay == [b'camera',b'lidar',b'old',b'new',b'current']
    # Retain the left-bracketing sample; coverage is reported, never inferred
    # from the configured window alone. Sparse input remains visible.
    summary=json.loads((capture.folder/'summary.json').read_text())
    assert summary['retained_pre_span_s']==12.
    assert summary['memory_evictions']==0
    assert json.loads((capture.folder/'summary.json').read_text())['complete']


def test_caps_preserve_bounded_recent_data_and_report_memory_gaps(tmp_path):
    capture = module.ObserverFailureCapture(tmp_path/'capture',memory_limit=8)
    capture.add('/points','PC',b'12345678')
    capture.add('/points','PC',b'recent')
    assert capture.memory_bytes == 6
    capture.trigger();capture.close()
    summary = json.loads((capture.folder/'summary.json').read_text())
    assert not summary['complete']
    assert summary['drop_reasons']=={'pre_memory_limit':1}
    assert summary['peak_memory_bytes']<=8


def test_disk_and_index_exhaustion_have_named_gaps(tmp_path):
    for name,limits,reason in [('disk',dict(disk_limit=30),'disk_limit'),
                               ('index',dict(index_limit=1),'index_limit')]:
        capture=module.ObserverFailureCapture(tmp_path/name,**limits)
        capture.add('/points','PC',b'first')
        capture.trigger()
        capture.add('/receipt','Receipt',b'exceeds remaining disk cap')
        capture.close()
        summary=json.loads((capture.folder/'summary.json').read_text())
        assert not summary['complete'] and summary['drop_reasons'][reason]>0
        assert summary['stored_bytes']<=capture.disk_limit
        assert summary['index_bytes']<=capture.index_limit


def test_closed_untriggered_capture_cannot_restart_from_late_feedback(tmp_path):
    from luggage_sim_runtime.observer_failure_capture import ObserverFailureCapture
    capture=ObserverFailureCapture(tmp_path/'closed')
    capture.close();capture.trigger()
    assert not (tmp_path/'closed').exists()


def test_busy_compression_does_not_block_admission_and_queue_overflow_is_explicit(tmp_path,monkeypatch):
    import threading
    import time
    entered=threading.Event();release=threading.Event()
    compress=module.gzip.compress
    def busy(*args,**kwargs):
        entered.set()
        assert release.wait(3.)
        return compress(*args,**kwargs)
    monkeypatch.setattr(module.gzip,'compress',busy)
    capture=module.ObserverFailureCapture(tmp_path/'busy',memory_limit=12)
    capture.add('/points','PC',b'12345678');capture.trigger()
    assert entered.wait(1.)
    try:
        began=time.monotonic()
        capture.add('/tf','TF',b'1234')
        capture.add('/tf','TF',b'overflow')
        assert time.monotonic()-began<.2
        assert capture.memory_bytes==12
        assert capture.drop_reasons=={'writer_queue_limit':1}
    finally:
        release.set();capture.close()
    assert capture.memory_bytes==0
    assert not json.loads((capture.folder/'summary.json').read_text())['complete']


def test_operation_stream_and_terminal_reserve_keep_independent_bytes_and_errors(tmp_path):
    now=[0.]
    early=module.ObserverFailureCapture(tmp_path/'operation',disk_limit=1,clock=lambda:now[0])
    early.add('/tf','TF',b'pre')
    terminal=early.fork_window(tmp_path/'terminal')
    early.trigger()
    now[0]=1.
    early.add('/tf','TF',b'post');terminal.add('/tf','TF',b'post')
    terminal.trigger();early.close();terminal.close()
    assert early.dropped>0
    assert terminal.dropped==0
    assert terminal.memory_bytes==0
    rows=[json.loads(line) for line in (terminal.folder/'index.jsonl').read_text().splitlines()]
    assert [row['raw_bytes'] for row in rows]==[3,4]


def test_source_time_pre_window_keeps_each_topic_left_bracket(tmp_path):
    capture=module.ObserverFailureCapture(tmp_path/'sim')
    for ns in range(0,21_000_000_000,1_000_000_000):
        capture.add('/fast','TF',b'f',stamp_ns=ns)
        if ns%5_000_000_000==0:capture.add('/slow','Info',b's',stamp_ns=ns)
    capture.trigger();capture.close()
    rows=[json.loads(line) for line in (capture.folder/'index.jsonl').read_text().splitlines()]
    for topic in ('/fast','/slow'):
        stamps=[row['source_stamp_ns'] for row in rows if row['topic']==topic]
        assert min(stamps)<=10_000_000_000 and max(stamps)==20_000_000_000
    assert capture.record_count==0


def test_persistent_tf_does_not_mix_wall_and_sim_time_or_round_source_identity(tmp_path):
    capture=module.ObserverFailureCapture(tmp_path/'stamps')
    for ns in (1,1_000_000_001,2_000_000_001):
        capture.add('/image','Image',b'raw',stamp_ns=ns)
    capture.add('/tf_static','TF',b'static',persistent='camera')
    capture.add('/image','Image',b'latest',stamp_ns=3_000_000_001)
    capture.trigger();capture.close()
    rows=[json.loads(line) for line in (capture.folder/'index.jsonl').read_text().splitlines()]
    assert [r['source_stamp_ns'] for r in rows if r['topic']=='/image']==[
        1,1_000_000_001,2_000_000_001,3_000_000_001]


def test_metadata_and_single_record_caps_are_explicit(tmp_path):
    capture=module.ObserverFailureCapture(tmp_path/'limits',record_limit=2,record_bytes_limit=3)
    capture.add('/a','PC',b'a');capture.add('/b','PC',b'b')
    capture.add('/huge','PC',b'four')
    capture.add('/c','PC',b'c')
    capture.trigger();capture.close()
    summary=json.loads((capture.folder/'summary.json').read_text())
    assert summary['peak_record_count']==2
    assert summary['drop_reasons']=={'record_bytes_limit':1,'pre_memory_limit':1}
    assert not summary['complete']


def test_writer_io_failure_is_terminal_and_new_records_are_reported(tmp_path,monkeypatch):
    import threading
    capture=module.ObserverFailureCapture(tmp_path/'io')
    done=threading.Event()
    def broken(row):
        done.set()
        raise OSError('controlled write failure')
    monkeypatch.setattr(capture,'_write',broken)
    capture.add('/tf','TF',b'raw');capture.trigger()
    assert done.wait(1.)
    capture.worker.join(1.)
    capture.add('/tf','TF',b'late')
    capture.close()
    summary=json.loads((capture.folder/'summary.json').read_text())
    assert not summary['complete']
    assert summary['drop_reasons']=={'writer_io_error':1,'writer_unavailable':1}
    assert summary['pending_records']==0
    assert 'controlled write failure' in summary['writer_error']


def test_drain_timeout_never_claims_immutable_or_complete_bytes(tmp_path,monkeypatch):
    import threading
    release=threading.Event();entered=threading.Event()
    capture=module.ObserverFailureCapture(tmp_path/'timeout',drain_timeout_s=.01)
    original=capture._write
    def blocked(row):
        entered.set()
        assert release.wait(2.)
        original(row)
    monkeypatch.setattr(capture,'_write',blocked)
    capture.add('/tf','TF',b'raw');capture.trigger()
    assert entered.wait(1.)
    try:
        capture.close()
        summary=json.loads((capture.folder/'summary.json').read_text())
        assert not summary['complete'] and not summary['immutable']
        assert summary['writer_active'] and summary['pending_records']==1
        assert summary['drop_reasons']=={'writer_drain_timeout':1}
    finally:
        release.set();capture.worker.join(2.)
    capture.close()
    summary=json.loads((capture.folder/'summary.json').read_text())
    assert summary['immutable'] and not summary['complete']


def test_bounded_post_window_keeps_each_topic_right_bracket_and_late_in_window(tmp_path):
    capture=module.ObserverFailureCapture(tmp_path/'bounded',clock=lambda:10000.)
    capture.add('/tf_static','TF',b'static',persistent='camera',stamp_ns=0)
    for second in range(11):
        capture.add('/fast','PC',b'pre',stamp_ns=second*10**9)
    capture.trigger(post_window_s=10.)
    for second in range(11,151):
        capture.add('/fast','PC',b'post',stamp_ns=second*10**9)
        if second%5==0:capture.add('/slow','Info',b'info',stamp_ns=second*10**9)
    capture.add('/fast','PC',b'late_delivery',stamp_ns=19*10**9)
    capture.add('/tf_static','TF',b'outside',persistent='camera',stamp_ns=0)
    capture.close()
    rows=[json.loads(line) for line in (capture.folder/'index.jsonl').read_text().splitlines()]
    assert max(r['source_stamp_ns'] for r in rows if r['topic']=='/fast')==21*10**9
    assert max(r['source_stamp_ns'] for r in rows if r['topic']=='/slow')==25*10**9
    assert rows[-1]['source_stamp_ns']==19*10**9
    summary=json.loads((capture.folder/'summary.json').read_text())
    assert summary['complete'] and summary['dropped_records']==0
    assert summary['post_deadline_source_s']==20.
    assert summary['outside_post_window_records']>100


def test_bounded_capture_without_initial_dynamic_stamp_uses_first_source_clock(tmp_path):
    capture=module.ObserverFailureCapture(tmp_path/'empty',clock=lambda:10000.)
    capture.trigger(post_window_s=10.)
    for second in (1,10,12,30):
        capture.add('/points','PC',b'p',stamp_ns=second*10**9)
    capture.close()
    summary=json.loads((capture.folder/'summary.json').read_text())
    assert summary['post_deadline_source_s']==11.
    assert summary['outside_post_window_records']==1


def test_operation_window_finishes_while_terminal_ring_retains_late_failure(tmp_path):
    now=[0.]
    early=module.ObserverFailureCapture(tmp_path/'operation',clock=lambda:now[0])
    for second in range(11):
        now[0]=second;early.add('/points','PC',b'pre',stamp_ns=second*10**9)
    terminal=early.fork_window(tmp_path/'terminal')
    early.trigger(post_window_s=10.)
    for second in range(11,151):
        now[0]=second
        for capture in (early,terminal):capture.add('/points','PC',b'new',stamp_ns=second*10**9)
    terminal.trigger()
    for second in range(151,156):
        now[0]=second;terminal.add('/points','PC',b'failure_post',stamp_ns=second*10**9)
    early.close();terminal.close()
    rows=[json.loads(line) for line in (terminal.folder/'index.jsonl').read_text().splitlines()]
    assert min(r['source_stamp_ns'] for r in rows)<=140*10**9
    assert max(r['source_stamp_ns'] for r in rows)==155*10**9
    assert early.dropped==terminal.dropped==0


def test_bounded_window_cannot_hide_in_window_disk_exhaustion(tmp_path):
    capture=module.ObserverFailureCapture(tmp_path/'small',disk_limit=1)
    capture.add('/points','PC',b'required',stamp_ns=10**9)
    capture.trigger(post_window_s=10.)
    capture.add('/points','PC',b'required_post',stamp_ns=2*10**9)
    capture.close()
    assert capture.dropped==2
    assert not json.loads((capture.folder/'summary.json').read_text())['complete']
