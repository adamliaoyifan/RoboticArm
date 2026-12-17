"""Black-box Unix client probes. The test owner controls the A solve barrier."""
import json
from pathlib import Path
from time import monotonic, monotonic_ns, sleep


def record(folder, response):
    with (Path(folder)/'transitions.jsonl').open('a') as file:
        print(json.dumps(dict(response, steady_ns=monotonic_ns())), file=file)
    return response


def commands(web, view):
    ref = dict(session_id=view.session_id, version=view.version)
    page = web.candidate('catalog', **ref, catalog_id='', offset=0)
    ref['catalog_id'] = page['catalog_id']
    return ref, [row['id'] for row in page['items']]


def completed(web, ref, request_id):
    until = monotonic()+60
    while monotonic() < until:
        status = web.candidate('progress', **ref, request_id=request_id)
        if status['state'] not in ('QUEUED', 'PLANNING'):
            return status
        sleep(.005)
    raise TimeoutError('MISSING_REPLY')


def exercise(web, view, directory, release, started):
    ref, ids = commands(web, view)
    assert len(ids) >= 2
    try:
        for index, key in enumerate('ABC'):
            if key == 'B':
                assert started.wait(25)
            result = record(directory, web.candidate('choose', **ref, placement_id=ids[index % len(ids)],
                                                      request_id=key))
            assert result['state'] == 'QUEUED' and result['sequence'] == index+1
        for key in 'AB':
            old = record(directory, completed(web, ref, key))
            assert old['state'] == 'SUPERSEDED' and not old['path']
    finally:
        release.set()
    latest = record(directory, completed(web, ref, 'C'))
    assert latest['sequence'] == 3 and latest['placement_id'] == ids[2 % len(ids)]
    for key in 'AB':
        assert record(directory, completed(web, ref, key))['state'] == 'SUPERSEDED'
    return latest


def measure(web, view, directory):
    ref, ids = commands(web, view)
    with (Path(directory)/'ack.csv').open('x') as stream:
        print('round,request,ack_ns', file=stream)
        for round_number in range(6):
            for index in range(10):
                key = f'round{round_number}-{index}'
                start = monotonic_ns()
                result = web.candidate('choose', **ref, placement_id=ids[index % len(ids)], request_id=key)
                elapsed = monotonic_ns()-start
                print(round_number, key, elapsed, sep=',', file=stream, flush=True)
                assert result['state'] == 'QUEUED'
                done = record(directory, completed(web, ref, key))
                assert done['state'] in ('VERIFIED', 'FAILED')
