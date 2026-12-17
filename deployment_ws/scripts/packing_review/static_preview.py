"""Read-only, operator-confirmed static scene study. Never emit an H2 handoff."""
from time import monotonic
from uuid import uuid4

from luggage_planning.deploy.manual_handoff import encode, snapshot_artifacts


def admit_static(session, baseline, control, files):
    from rclpy.serialization import serialize_message
    ports, scan, args = session.ports, session.scan, session.args
    if control.get('challenge_id') != session.challenge or not control.get('static_confirmed'):
        raise ValueError('需要确认预扫描现场保持不变')
    session.challenge = uuid4().hex
    request = uuid4().hex
    deadline = monotonic() + args.service_timeout_s
    source = baseline['identity']
    control = dict(control, owner_id=scan.owner_id, epoch=scan.epoch, issued_ns=ports.now())
    files.update({'control.json': encode(control), 'prescan.json': encode(baseline)})
    owner, calibration, live = ports.identity(deadline)
    captured = ports.capture(scan, request, deadline)
    files.update(snapshot_artifacts(captured))
    current = captured.source
    if (current.map_revision != source['map_revision']
            or current.observed_revision <= source['observed_revision']
            or current.last_integrated_stamp_ns <= source['last_integrated_stamp_ns']
            or current.geometry_hash != source['geometry_hash']
            or current.config_digest != source['config_digest']):
        raise ValueError('静态预扫描版本已变化，需重新核验并保存')
    # A current sensor heartbeat need not see the ULD from the pickup pose.
    # It cannot certify a new scan. Keep this evidence outside H2.
    heartbeat = next((r for r in reversed(ports.receipts)
        if r.status == 'INTEGRATED' and r.accepted_points and r.sensor_id and r.observation_id
        and scan.opened_ns < r.input_stamp_ns <= current.last_integrated_stamp_ns
        and str(r.identity.epoch) == scan.epoch and r.identity.map_revision == current.map_revision
        and r.identity.geometry_hash == current.geometry_hash and r.identity.config_digest == current.config_digest
        and scan.baseline_observed_revision < r.identity.observed_revision <= current.observed_revision), None)
    if heartbeat is None:
        raise ValueError('未收到对应预扫描版本的传感器回执')
    files['heartbeat.cdr'] = serialize_message(heartbeat)
    files['validity.cdr'] = serialize_message(live)
    report = scan.admit(captured, control, owner_id=owner, calibration_sha256=calibration,
        valid=live.state == 'VALID' and str(live.epoch) == scan.epoch
              and live.generation == current.validity_generation,
        now_ns=ports.now(), age_ns=args.max_age_ms*10**6, region=args.region)
    files['target.json'] = encode(report)
    session.emit(target=report, request_id=request, mode='STATIC_STUDY')
    if scan.phase != 'READY':
        raise ValueError('预扫描目标区域实测覆盖不足')
    return request, captured


def study(session, baseline, control, anchor):
    ports, scan, args = session.ports, session.scan, session.args
    folder = args.out/'static-study'
    folder.mkdir()
    files = {}
    try:
        request, captured = admit_static(session, baseline, control, files)
        (_, joints), _ = ports.measured_joints()
        if any(abs(a-b) > args.stationary_tolerance_rad for a,b in zip(anchor, joints)):
            raise ValueError('已离开启动观察位')
        receipt = ports.preview(scan, captured, request, files,
                                monotonic()+args.service_timeout_s+args.prepare_budget_s)
        receipt.update(status='STATIC_STUDY_ONLY', authorized=False,
                       prescan_sha256=baseline['checkpoint_sha256'])
        files['study.json'] = encode(receipt)
        return folder, receipt, captured
    finally:
        for name, data in files.items():
            (folder/name).write_bytes(data)
