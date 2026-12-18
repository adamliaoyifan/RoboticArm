import json

import pytest

from sampling_pairs import compare


@pytest.mark.parametrize('factor,passed',[(1.04,True),(1.06,False)])
def test_overhead(tmp_path, factor, passed):
    for mode in ['on','off']:
        path = tmp_path/('probe-'+mode+'1')
        path.mkdir()
        receipt = dict(sampled=mode=='on', exit=0,residuals=[],seconds=factor if mode=='on' else 1.)
        (path/'process.json').write_text(json.dumps(receipt))
        (path/'windows.json').write_text(json.dumps([dict(n=30,case='gazebo')]))
        (path/'summary.json').write_text(json.dumps(dict(capture_ok=True)))
    assert compare(tmp_path,'probe',1)['passed'] is passed
    (path/'windows.json').write_text(json.dumps([dict(n=30,case='different')]))
    with pytest.raises(ValueError, match='workloads'):
        compare(tmp_path,'probe',1)
