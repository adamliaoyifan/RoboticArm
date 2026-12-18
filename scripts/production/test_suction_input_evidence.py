"""Optional simulation capture preserves actual pinned perception inputs."""
import gzip
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from luggage_msgs.msg import DetectionFrame, SuctionTopDomainV2
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Image, CameraInfo, PointCloud2

from luggage_perception.suction_input_capture import SuctionInputCapture
from test_suction_patch_evaluator import INTR, NadirRenderer, make_b1_case, make_model, run_evaluator
from suction_input_evidence import configure_capture, audit_selected_inputs
from luggage_sim_runtime.acquisition_capture import RGB_TOPIC, RGB_ASSOCIATION_POLICY


def test_enabled_capture_reaches_actual_child_without_changing_other_environment(tmp_path):
    env = dict(os.environ, UNRELATED_CAPTURE_TEST='preserved', ELFIN_SUCTION_INPUT_CAPTURE='/old')
    original = dict(env)
    assert not configure_capture(env, tmp_path, enabled=False)['managed']
    assert env == original
    receipt = configure_capture(env, tmp_path, enabled=True)
    assert receipt['managed'] and receipt['enabled']
    child = subprocess.check_output([sys.executable, '-c',
        'import json,os;print(json.dumps([os.environ["ELFIN_SUCTION_INPUT_CAPTURE"],os.environ["UNRELATED_CAPTURE_TEST"]]))'],
        env=env, text=True)
    assert json.loads(child) == [str(tmp_path/'suction_inputs'), 'preserved']
    assert {key: value for key,value in env.items() if key != 'ELFIN_SUCTION_INPUT_CAPTURE'} == {
        key: value for key,value in original.items() if key != 'ELFIN_SUCTION_INPUT_CAPTURE'}


def capture_fixture(tmp_path):
    case, _ = make_b1_case(NadirRenderer(), 0., 30., 1., 11, 1.)
    case.depth_mm[:] = case.depth_mm.astype(np.uint16)
    model = make_model()
    _, top, expected = run_evaluator(case, model)
    assert expected is not None and expected.accepted
    frame = DetectionFrame(instance_id=expected.instance_id, generation=expected.generation)
    stamp = 10**9
    frame.header.stamp.sec = 1
    frame.header.frame_id = 'world'
    image = Image(height=case.depth_mm.shape[0], width=case.depth_mm.shape[1], encoding='16UC1',
        step=case.depth_mm.shape[1]*2, data=case.depth_mm.astype(np.uint16).tobytes())
    image.header.stamp.sec = 1
    image.header.frame_id = 'camera_depth_optical_frame'
    region = np.zeros(case.depth_mm.shape, dtype=bool)
    x0,y0,x1,y1 = case.bbox
    region[max(0,y0):max(0,y1),max(0,x0):max(0,x1)] = True
    capture = SuctionInputCapture(tmp_path/'suction_inputs')
    capture.stage(case.depth_mm, INTR, case.mat4, top, region, model, expected, stamp_ns=stamp)
    assert capture.pin(expected.instance_id, expected.generation, stamp)['status'] == 'saved'
    directory = tmp_path/'driver/pickup_acquisition_1'
    directory.mkdir(parents=True)
    records = []
    rgb = Image(header=image.header, height=image.height, width=image.width,
        encoding='rgb8', step=image.width*3, data=bytes(image.height*image.width*3))
    for topic,message in (('/luggage/perception/detection_frame',frame),
                          ('/luggage/preprocessed/camera/depth/image',image),
                          (RGB_TOPIC,rgb),
                          ('/luggage/preprocessed/camera/depth/camera_info',CameraInfo(header=image.header)),
                          ('/luggage/semantic/mask',image),
                          ('/luggage/semantic/instance_mask',image),
                          ('/luggage/semantic/cargo_points',PointCloud2(header=image.header))):
        raw = bytes(serialize_message(message))
        name = f'{len(records):04d}.cdr.gz'
        (directory/name).write_bytes(gzip.compress(raw))
        kind = type(message)
        records.append(dict(topic=topic, ros_type=kind.__module__+'.'+kind.__name__,file=name,
                            sha256=hashlib.sha256(raw).hexdigest(),acquisition_stamp_ns=stamp))
    (directory/'manifest.json').write_text(json.dumps(dict(records=records,
        acquisition_stamp_ns=stamp,selected_acquisition_complete=True)))
    domain = SuctionTopDomainV2(header=frame.header, instance_id=frame.instance_id,
        generation=frame.generation,valid=True)
    raw = bytes(serialize_message(domain))
    (directory.parent/'0000_top_domain.cdr').write_bytes(raw)
    (directory.parent/'manifest.json').write_text(json.dumps(dict(records=[dict(file='0000_top_domain.cdr',
        ros_type=type(domain).__module__+'.'+type(domain).__name__,sha256=hashlib.sha256(raw).hexdigest())])))
    return tmp_path/'suction_inputs/case-000', directory


def test_actual_staged_pinned_inputs_match_exact_selected_raw_acquisition(tmp_path):
    capture_fixture(tmp_path)
    result = audit_selected_inputs(tmp_path)
    assert result['status'] == 'COMPLETE' and result['complete']
    assert result['selected_count'] == result['captured_count'] == 1
    row = result['selected'][0]
    assert row['stamp_ns'] == 10**9 and row['depth_equal']
    assert row['instance_id'] == 'box-1' and row['generation'] == 7
    assert len(row['inputs_sha256']) == len(row['record_sha256']) == 64


@pytest.mark.parametrize('condition,reason',[
    ('stamp','EXACT_CONSUMED_INPUT_NOT_UNIQUE'),
    ('instance','EXACT_CONSUMED_INPUT_NOT_UNIQUE'),
    ('generation','EXACT_CONSUMED_INPUT_NOT_UNIQUE'),
    ('depth','SELECTED_DEPTH_DIFFERS_FROM_CONSUMED_INPUT'),
    ('missing_npz','FileNotFoundError'),
    ('missing_record','EXACT_CONSUMED_INPUT_NOT_UNIQUE'),
    ('corrupt_cdr','SELECTED_CDR_HASH_MISMATCH'),
    ('frame','CONSUMED_INPUT_METADATA_MISMATCH'),
    ('corrupt_record','Expecting property name'),
])
def test_missing_or_conflicting_capture_is_incomplete_evidence(tmp_path, condition, reason):
    case, directory = capture_fixture(tmp_path)
    record_path = case/'record.json'
    record = json.loads(record_path.read_text())
    if condition == 'stamp': record['stamp_ns'] += 1
    elif condition == 'instance': record['identity'][0] = 'different-box'
    elif condition == 'generation': record['identity'][1] += 1
    elif condition == 'frame': record['frame'] = 'wrong_frame'
    record_path.write_text(json.dumps(record))
    if condition == 'depth':
        with np.load(case/'inputs.npz', allow_pickle=False) as archive:
            arrays = {key: archive[key] for key in archive.files}
        arrays['depth_mm'] = np.zeros_like(arrays['depth_mm'])
        np.savez_compressed(case/'inputs.npz', **arrays)
    elif condition == 'missing_npz': (case/'inputs.npz').unlink()
    elif condition == 'missing_record': record_path.unlink()
    elif condition == 'corrupt_cdr': (directory/'0000.cdr.gz').write_bytes(gzip.compress(b'wrong'))
    elif condition == 'corrupt_record': record_path.write_text('{bad-json')
    result = audit_selected_inputs(tmp_path)
    assert result['status'] == 'INCOMPLETE' and not result['complete']
    assert any(reason in row['reason'] for row in result['selected']+result['invalid'] if 'reason' in row)


def test_no_selected_acquisition_never_claims_a_measured_capture(tmp_path):
    result = audit_selected_inputs(tmp_path)
    assert result['complete'] and result['status'] == 'NOT_EVALUATED'
    assert result['selected_count'] == 0


@pytest.mark.parametrize('name,valid',[('0000_failure_top_domain.cdr',True),
    ('0000_failure_top_domain.cdr',False),('0000_top_domain.cdr',False)])
def test_failure_or_invalid_domains_are_not_selected_acquisitions(tmp_path,name,valid):
    folder=tmp_path/'driver';folder.mkdir()
    domain=SuctionTopDomainV2(instance_id='not-selected',generation=2,valid=valid)
    domain.header.stamp.sec=40
    raw=bytes(serialize_message(domain));(folder/name).write_bytes(raw)
    (folder/'manifest.json').write_text(json.dumps(dict(records=[dict(file=name,
        ros_type=type(domain).__module__+'.'+type(domain).__name__,sha256=hashlib.sha256(raw).hexdigest())])))
    result=audit_selected_inputs(tmp_path)
    assert result['status']=='NOT_EVALUATED' and result['selected_count']==0


@pytest.mark.parametrize('change',['missing_window','different_stamp','different_instance','duplicate'])
def test_actual_domain_receipts_expose_missing_windows_and_deduplicate(tmp_path, change):
    import shutil
    from rclpy.serialization import deserialize_message
    _, directory = capture_fixture(tmp_path)
    driver = directory.parent
    if change == 'missing_window':
        shutil.rmtree(directory)
    else:
        manifest = json.loads((driver/'manifest.json').read_text())
        if change in ('different_stamp','different_instance'):
            domain = deserialize_message((driver/'0000_top_domain.cdr').read_bytes(), SuctionTopDomainV2)
            if change == 'different_stamp': domain.header.stamp.sec += 1
            else: domain.instance_id = 'a-different-instance'
            raw = bytes(serialize_message(domain))
            (driver/'0000_top_domain.cdr').write_bytes(raw)
            manifest['records'][0]['sha256'] = hashlib.sha256(raw).hexdigest()
        else:
            shutil.copyfile(driver/'0000_top_domain.cdr',driver/'0001_top_domain.cdr')
            manifest['records'].append(dict(manifest['records'][0],file='0001_top_domain.cdr'))
        (driver/'manifest.json').write_text(json.dumps(manifest))
    result = audit_selected_inputs(tmp_path)
    if change == 'duplicate':
        assert result['status'] == 'COMPLETE' and result['selected_count'] == 1
    else:
        assert result['status'] == 'INCOMPLETE' and not result['complete']
        assert any(row.get('reason') == 'SELECTED_RAW_ACQUISITION_MISSING' for row in result['selected'])


def test_real_runner_finally_tears_down_owned_stub_launch_when_audit_raises(tmp_path, monkeypatch):
    # Exercise runner main/finally, replacing only ROS/OS process boundaries.
    spec = importlib.util.spec_from_file_location('capture_simulation_runner', Path(__file__).with_name('simulation.py'))
    runner = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runner)
    root = tmp_path/'workspace'
    root.mkdir()
    config = root/'config'
    config.mkdir()
    profile = config/'joint_operation.profile.yaml'
    profile.write_text('operation_mode: joint_operation\n')
    semantic = tmp_path/'semantic'
    semantic.mkdir(); (semantic/'DEPLOYED.json').write_text('{}')
    receipt = tmp_path/'build.json'
    receipt.write_text(json.dumps(dict(passed=True, source_after={},packages=[])))
    output = tmp_path/'run'
    calls = []
    node = SimpleNamespace(count_publishers=lambda topic: 0,destroy_node=lambda: calls.append('destroy_node'))
    fake_ros = SimpleNamespace(init=lambda: None, create_node=lambda name: node,
        spin_once=lambda *a,**k: None, shutdown=lambda: calls.append('shutdown'))
    import rclpy
    for name, value in vars(fake_ros).items():
        monkeypatch.setattr(rclpy, name, value)
    monkeypatch.setattr(runner, 'ROOT', root)
    monkeypatch.setattr(runner, 'Path', lambda path: tmp_path/'absent.pid' if str(path)=='/tmp/elfin_humble_sim.pid' else Path(path))
    monkeypatch.setattr(runner, 'get_package_share_directory', lambda package: str(root))
    monkeypatch.setattr(runner, 'residuals', lambda: [])
    ticks = iter(range(100))
    monkeypatch.setattr(runner.time, 'monotonic', lambda: float(next(ticks)))
    monkeypatch.setattr(runner.subprocess, 'check_output', lambda *a,**k: 'a076314\n')
    fake_launch = SimpleNamespace(pid=12345,poll=lambda: 1,returncode=1,wait=lambda **k: 1)
    def launch(command, **kwargs):
        calls.append(('launch_env', kwargs['env']['ELFIN_SUCTION_INPUT_CAPTURE']))
        return fake_launch
    monkeypatch.setattr(runner.subprocess, 'Popen', launch)
    def teardown(command, **kwargs):
        calls.append(('teardown', command))
        return SimpleNamespace(returncode=0,stdout='owned fixture stopped',stderr='')
    monkeypatch.setattr(runner.subprocess, 'run', teardown)
    monkeypatch.setattr(runner, 'audit_selected_inputs', lambda folder: (_ for _ in ()).throw(ValueError('audit fixture failure')))
    monkeypatch.setattr(sys, 'argv', ['simulation.py','--evidence',str(output),'--semantic-deps',str(semantic),
        '--build-receipt',str(receipt),'--profile-config',str(profile),'--capture-suction-inputs'])
    assert runner.main() == 1
    result = json.loads((output/'manifest.json').read_text())
    assert result['suction_input_capture']['audit_error'] == 'ValueError:audit fixture failure'
    assert ('launch_env', str(output/'suction_inputs')) in calls
    teardown_call = next(row for row in calls if isinstance(row, tuple) and row[0]=='teardown')
    assert teardown_call[1][teardown_call[1].index('--owned-pgid')+1] == '12345'
    assert result['teardown_exit_code'] == 0 and 'shutdown' in calls and 'destroy_node' in calls


def test_incomplete_acquisition_is_one_selection_with_retained_failure(tmp_path):
    _, directory = capture_fixture(tmp_path)
    path = directory/'manifest.json'
    manifest = json.loads(path.read_text())
    manifest['selected_acquisition_complete'] = False
    path.write_text(json.dumps(manifest))
    result = audit_selected_inputs(tmp_path)
    assert result['status'] == 'INCOMPLETE'
    assert result['selected_count'] == 1
    row, = result['selected']
    assert row['instance_id'] == 'box-1' and row['generation'] == 7
    assert row['reason'] == 'SELECTED_ACQUISITION_INCOMPLETE'


def test_duplicate_acquisition_directories_do_not_create_extra_selections(tmp_path):
    import shutil
    _, directory = capture_fixture(tmp_path)
    shutil.copytree(directory, directory.with_name('pickup_acquisition_2'))
    result = audit_selected_inputs(tmp_path)
    assert result['status'] == 'INCOMPLETE' and result['selected_count'] == 1
    assert result['selected'][0]['reason'] == 'SELECTED_ACQUISITION_NOT_UNIQUE'


def test_acquisition_without_receipt_inventory_cannot_claim_complete(tmp_path):
    _, directory = capture_fixture(tmp_path)
    (directory.parent/'manifest.json').unlink()
    result = audit_selected_inputs(tmp_path)
    assert result['status'] == 'INCOMPLETE' and result['selected_count'] == 0
    assert any(row['reason'] == 'SELECTION_INVENTORY_MISSING' for row in result['invalid'])


@pytest.mark.parametrize('complete', [True, False])
def test_offline_audit_cli_preserves_verdict_count_and_output(tmp_path, complete):
    _, directory = capture_fixture(tmp_path)
    path = directory/'manifest.json'
    manifest = json.loads(path.read_text())
    manifest['selected_acquisition_complete'] = complete
    path.write_text(json.dumps(manifest))
    output = tmp_path/'new-audit.json'
    command = [sys.executable, str(Path(__file__).with_name('suction_input_evidence.py')),
               str(tmp_path), '--output', str(output)]
    result = subprocess.run(command, capture_output=True, text=True)
    assert result.returncode == (0 if complete else 1), result.stderr
    audit = json.loads(output.read_text())
    assert audit == json.loads(result.stdout)
    assert audit['selected_count'] == 1
    assert audit['status'] == ('COMPLETE' if complete else 'INCOMPLETE')
    if not complete:
        assert audit['selected'][0]['reason'] == 'SELECTED_ACQUISITION_INCOMPLETE'
    preserved = output.read_bytes()
    repeated = subprocess.run(command, capture_output=True, text=True)
    assert repeated.returncode == 2 and output.read_bytes() == preserved


@pytest.mark.parametrize('condition,offset,reason', [
    ('healthy', 0, None),
    ('healthy', -67_000_000, None),
    ('healthy', 67_000_000, None),
    ('healthy', -67_000_001, 'SELECTED_RGB_OUTSIDE_WINDOW'),
    ('healthy', 67_000_001, 'SELECTED_RGB_OUTSIDE_WINDOW'),
    ('missing', 0, 'SELECTED_RGB_MISSING'),
    ('frame', -67_000_000, 'SELECTED_RGB_FRAME_MISMATCH'),
    ('stamp', -67_000_000, 'SELECTED_RGB_STAMP_MISMATCH'),
    ('corrupt', -67_000_000, 'SELECTED_CDR_HASH_MISMATCH'),
    ('duplicate', -67_000_000, 'SELECTED_RGB_NOT_UNIQUE'),
    ('depth', -67_000_000, 'SELECTED_ACQUISITION_INCOMPLETE'),
    ('mask', -67_000_000, 'SELECTED_ACQUISITION_INCOMPLETE'),
    ('exact_policy', -67_000_000, 'SELECTED_RGB_OUTSIDE_WINDOW'),
])
def test_rgb_association_through_actual_audit_cli(tmp_path, condition, offset, reason):
    from rclpy.serialization import deserialize_message
    _, directory = capture_fixture(tmp_path)
    path = directory/'manifest.json'
    manifest = json.loads(path.read_text())
    row = next(row for row in manifest['records'] if row['topic'] == RGB_TOPIC)
    image = deserialize_message(gzip.decompress((directory/row['file']).read_bytes()), Image)
    stamp = 1_000_000_000+offset
    image.header.stamp.sec, image.header.stamp.nanosec = divmod(stamp, 10**9)
    row['acquisition_stamp_ns'] = stamp
    if condition == 'frame': image.header.frame_id = 'unrelated_optical_frame'
    if condition == 'stamp': image.header.stamp.nanosec += 1
    raw = bytes(serialize_message(image))
    row['sha256'] = hashlib.sha256(raw).hexdigest()
    (directory/row['file']).write_bytes(gzip.compress(b'corrupted' if condition == 'corrupt' else raw))
    if offset:
        manifest.update(selected_acquisition_complete=False, missing_at_acquisition=[RGB_TOPIC])
    if condition == 'missing':
        manifest['records'].remove(row)
    elif condition == 'duplicate':
        manifest['records'].append(dict(row))
    elif condition in ('depth', 'mask'):
        topic = ('/luggage/preprocessed/camera/depth/image' if condition == 'depth'
                 else '/luggage/semantic/mask')
        next(r for r in manifest['records'] if r['topic'] == topic)['acquisition_stamp_ns'] -= 1
    path.write_text(json.dumps(manifest))
    command = [sys.executable, str(Path(__file__).with_name('suction_input_evidence.py')),
               str(tmp_path), '--output', str(tmp_path/'audit.json')]
    if condition == 'exact_policy': command.extend(['--rgb-policy', 'exact'])
    completed = subprocess.run(command, capture_output=True, text=True)
    assert completed.returncode == (1 if reason else 0), completed.stderr
    result = json.loads((tmp_path/'audit.json').read_text())
    assert result['status'] == ('INCOMPLETE' if reason else 'COMPLETE')
    if reason:
        assert reason in result['selected'][0]['reason']
    else:
        association = result['selected'][0]['rgb_association']
        assert association['offset_ns'] == offset
        assert association['rgb_stamp_ns'] == stamp
        assert association['policy'] == RGB_ASSOCIATION_POLICY


def test_declared_thirty_arrivals_keep_all_selected_inputs_without_eviction(tmp_path):
    from dataclasses import dataclass
    from types import SimpleNamespace
    from suction_input_evidence import configure_capture_limits
    from luggage_perception.suction_input_capture import SuctionInputCapture
    @dataclass
    class Top:
        plane_labels:object
    @dataclass
    class Evaluation:
        instance_id:str
        generation:int=1
        stamp:float=1.
        frame:str='fixture_optical'
    env={};configure_capture(env,tmp_path,enabled=True)
    receipt=configure_capture_limits(env,tmp_path,box_count=30,extra_views=4,prepick_replans=0)
    assert receipt['limits']['max_identities']==150 and receipt['limits']['per_identity']==5
    capture=SuctionInputCapture.from_environment(env['ELFIN_SUCTION_INPUT_CAPTURE'],env)
    first=None
    for index in range(30):
        evaluation=Evaluation('arrival-'+str(index));stamp=index+1
        capture.stage(np.ones((2,2)),SimpleNamespace(fx=1.,fy=1.,cx=0.,cy=0.),np.eye(4),
            Top(np.zeros((2,2))),None,SimpleNamespace(as_dict=lambda:{}),evaluation,stamp_ns=stamp)
        result=capture.pin(evaluation.instance_id,1,stamp)
        assert result['status']=='saved'
        if index==0:first=(capture.root/result['case']/'inputs.npz').read_bytes()
    assert len(list(capture.root.glob('case-*/inputs.npz')))==30
    assert (capture.root/'case-000/inputs.npz').read_bytes()==first
    assert capture.pin('arrival-0',1,1)['status']=='already_saved'
    consumed=json.loads((capture.root/'configuration.json').read_bytes())
    assert consumed['sha256']==receipt['sha256'] and consumed['limits']==receipt['limits']
    with pytest.raises(ValueError,match='BINDING'):
        SuctionInputCapture.from_environment(tmp_path/'other',env)

def make_local_capture(folder):
    from rclpy.serialization import deserialize_message
    from luggage_perception.pickup_evidence_store import PickupStore, case_path
    from suction_input_evidence import configure_capture_limits

    _, directory = capture_fixture(folder)
    env = {}
    configure_capture(env, folder, enabled=True)
    configure_capture_limits(env, folder, box_count=1, extra_views=0, prepick_replans=0,
                             local_pickup=True)
    SuctionInputCapture.from_environment(folder/'suction_inputs', env)
    path = directory/'manifest.json'
    window = json.loads(path.read_text())

    def read(index, cls):
        raw = (directory/window['records'][index]['file']).read_bytes()
        return deserialize_message(gzip.decompress(raw), cls)

    frame = read(0, DetectionFrame)
    frame.box.header = frame.header
    domain = deserialize_message((directory.parent/'0000_top_domain.cdr').read_bytes(), SuctionTopDomainV2)
    messages = dict(rgb=read(2, Image), depth=read(1, Image), depth_info=read(3, CameraInfo),
                    rgb_info=read(3, CameraInfo), mask=read(4, Image), instance_mask=read(5, Image),
                    cloud=read(6, PointCloud2), detections=frame, pick=frame.box, top_domain=domain)
    frames = [SimpleNamespace(topic=key, message=msg, stamp_ns=10**9, received_ns=1, frame_id='')
              for key, msg in messages.items()]
    root = Path(env['ELFIN_LOCAL_PICKUP_CAPTURE'])
    PickupStore(root, 16*1024**2).save(dict(request_id='test', observation_id='obs', success=True,
        instance_id=frame.instance_id, generation=frame.generation, rgb_stamp_ns=10**9,
        depth_stamp_ns=10**9, missing={}), frames, None)
    window['records'].pop(2)
    window.update(selected_acquisition_complete=False, missing_at_acquisition=[RGB_TOPIC])
    path.write_text(json.dumps(window))
    return case_path(root, 'test')


@pytest.mark.parametrize('fault,expected', [
    ('none', None),
    ('wrong_box', 'LOCAL_PICKUP_NOT_UNIQUE'),
    ('corrupt', 'LOCAL_PICKUP_CORRUPT_CDR'),
    ('wrong_stamp', 'LOCAL_PICKUP_STAMP_MISMATCH'),
    ('duplicate', 'LOCAL_PICKUP_NOT_UNIQUE'),
    ('missing_rgb', 'LOCAL_PICKUP_CHANNELS'),
    ('domain_timestamp', 'LOCAL_PICKUP_STAMP_MISMATCH:top_domain'),
    ('passive_cloud', 'SELECTED_CDR_HASH_MISMATCH:/luggage/semantic/cargo_points'),
])
def test_exact_local_capture_when_passive_rgb_is_missing(tmp_path, fault, expected):
    folder = make_local_capture(tmp_path)
    path = folder/'manifest.json'
    record = json.loads(path.read_bytes())
    if fault == 'wrong_box':
        record['generation'] += 1
    elif fault == 'wrong_stamp':
        record['rgb_stamp_ns'] -= 1
    elif fault == 'corrupt':
        (folder/'0000.cdr').write_bytes(b'corrupt')
    elif fault == 'duplicate':
        import shutil
        shutil.copytree(folder, folder.parent/'duplicate')
    elif fault == 'missing_rgb':
        record['records'].pop(0)
    elif fault == 'domain_timestamp':
        from rclpy.serialization import deserialize_message
        row = next(r for r in record['records'] if r['topic'] == 'top_domain')
        cdr = folder/row['file']
        message = deserialize_message(cdr.read_bytes(), SuctionTopDomainV2)
        message.header.stamp.nanosec += 1
        cdr.write_bytes(serialize_message(message))
        row['sha256'] = hashlib.sha256(cdr.read_bytes()).hexdigest()
    elif fault == 'passive_cloud':
        window = tmp_path/'driver/pickup_acquisition_1'
        rows = json.loads((window/'manifest.json').read_bytes())['records']
        row = next(r for r in rows if r['topic'] == '/luggage/semantic/cargo_points')
        (window/row['file']).write_bytes(gzip.compress(b'corrupt'))
    path.write_text(json.dumps(record))
    result = audit_selected_inputs(tmp_path)
    row, = result['selected']
    assert result['complete'] == (expected is None), result
    if expected:
        assert row['reason'] == expected
    else:
        assert row['rgb_association']['exact']
        assert row['local_pickup']['observation_id'] == 'obs'
        assert row['depth_equal']
