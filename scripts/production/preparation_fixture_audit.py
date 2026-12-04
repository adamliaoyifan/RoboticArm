"""Audit frozen preparation fixtures without starting native or motion nodes."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import traceback

from connection_model_resources import verify_resources
from preparation_replay_fixture import build_fixture


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    folder=args.inputs.resolve()
    if folder.is_file():
        folder=folder.parent
    raw=(folder/'manifest.json').read_bytes();inputs=json.loads(raw)
    report=dict(schema='preparation-fixture-audit-v1',input_manifest_sha256=hashlib.sha256(raw).hexdigest(),
        cases=[],errors=[],nodes_started=0,passed=False,
        scope='Measured digest and immutable map reconstruction only; no planning or execution claim.')
    began=time.monotonic()
    try:
        if not inputs['capture_complete'] or inputs['errors']:
            raise ValueError('COMPLETE_PREPARATION_INPUT_REQUIRED')
        verify_resources(inputs['model_resources'])
        for index in range(len(inputs['cases'])):
            fixture=build_fixture(folder,inputs,index)
            report['cases'].append(dict(index=index,request_id=fixture['request'].request_id,
                domain_sha256=fixture['context'].domain_sha256,
                policy_sha256=fixture['context'].policy_sha256,
                samples_sha256=fixture['context'].samples_sha256,
                map_content_sha256=fixture['snapshot'].source.content_sha256,
                map_revision=fixture['snapshot'].source.map_revision,
                volume_dimensions=list(fixture['snapshot'].volume.dimensions_xyz),
                original_success=fixture['case']['original_success']))
        report['passed']=True
    except Exception as error:
        report['errors'].append(type(error).__name__+': '+str(error))
        report['failure']=traceback.format_exc()
    report['wall_s']=time.monotonic()-began
    report['verdict']='PASS' if report['passed'] else 'FAIL'
    with args.output.open('x') as stream:stream.write(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(passed=report['passed'],cases=len(report['cases']),errors=report['errors'])))
    return 0 if report['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
