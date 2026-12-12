"""Offline inventory of selected inputs, driver request timing and LiDAR receipts."""
from collections import Counter

import lidar_evidence
from packing_diagnosis.evidence import driver_message, raw_record, read_json
from semantic_assets import digest


def detect_requests(run, records, selected):
    """The serial three-box driver records request, response, then selected domain."""
    expected = {(r['instance_id'], r['generation'], r['stamp_ns']) for r in selected if r['complete']}
    requests = []
    for index, request in enumerate(records):
        if not request['file'].endswith('_detect_request.cdr'):
            continue
        start = request['wall_monotonic']
        row = dict(request=request['file'], started_s=start, matched=False)
        requests.append(row)
        following = records[index + 1:index + 3]
        if not following or not following[0]['file'].endswith('_detect_response.cdr'):
            row['reason'] = 'missing_response'
            continue
        raw_record(run / 'driver', request)
        response = driver_message(run, following[0])
        end = following[0]['wall_monotonic']
        row.update(response=following[0]['file'], finished_s=end, elapsed_ms=(end - start) * 1000,
                   success=response.success, message=response.message, detections=len(response.luggage))
        if len(following) < 2 or not following[1]['file'].endswith('_top_domain.cdr'):
            row['reason'] = 'missing_domain'
            continue
        domain = driver_message(run, following[1])
        stamp = lidar_evidence.stamp_ns(domain)
        key = domain.instance_id, domain.generation, stamp
        matches = [box for box in response.luggage if box.header == domain.header]
        row.update(instance_id=key[0], generation=key[1], stamp_ns=stamp,
                   frame=domain.header.frame_id, candidates=sum(len(b.suction_candidates) for b in matches))
        if response.success and end >= start and domain.valid and key in expected and len(matches) == 1:
            row['matched'] = True
            expected.remove(key)
        else:
            row['reason'] = 'unmatched_selection'
    return requests


def history(run, selection):
    directory = run / selection['acquisition']
    path = directory / 'manifest.json'
    capture = read_json(path)
    counts = Counter()
    for record in capture['records']:
        raw_record(directory, dict(record, bytes=record['raw_bytes']))
        counts[record['topic']] += 1
    return dict(manifest=str(path.relative_to(run)), sha256=digest(path),
                history_ns=capture['history_ns'], counts=counts)


def inspect_run(run, model_assets, allow_priors):
    from suction_input_evidence import audit_selected_inputs

    manifest = read_json(run / 'manifest.json')
    driver = read_json(run / 'driver/manifest.json')
    launch = read_json(run / 'runtime/launch.json')
    selected = audit_selected_inputs(run, rgb_policy='exact')
    requests = detect_requests(run, driver['records'], selected['selected'])
    paths = ('manifest.json', 'driver/manifest.json', 'runtime/launch.json', 'input_profile.yaml')
    hashes = {name: digest(run / name) for name in paths}
    histories = [history(run, row) for row in selected['selected'] if row['complete']]
    lidar = lidar_evidence.analyze(run, allow_priors=allow_priors)
    missing = []
    count = manifest.get('box_count')
    if not count or selected['status'] != 'COMPLETE' or selected['selected_count'] != count:
        missing.append('selected_inputs')
    if not count or len(requests) != count or not all(row['matched'] for row in requests):
        missing.append('driver_selections')
    if not lidar['complete']:
        missing.append('lidar')
    if manifest['profile_sha256'] != hashes['input_profile.yaml']:
        missing.append('profile_hash')
    if not model_assets:
        missing.append('model_assets')
    return dict(status='not_evaluated' if missing else 'complete', missing=missing,
                scope='Retained input and driver receipt inventory only',
                run=str(run), revision=manifest['revision'], dirty=manifest['dirty'],
                box_count=count, outcome=driver['outcome'], environment=manifest['environment'],
                seeds={k: v for k, v in launch['resolved'].items() if 'seed' in k},
                recorded_assets=read_json(model_assets) if model_assets else None,
                run_sha256=hashes, selected=selected, histories=histories,
                driver_monotonic=requests, lidar=lidar)
