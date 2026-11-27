#!/usr/bin/env python3
"""Capture closed seed2 box3 only; deduplicate payloads by their verified raw SHA."""
from collections import Counter
import gzip
import hashlib
import json
from pathlib import Path
import zipfile

HERE = Path(__file__).resolve().parent
RUN = HERE.parent/'seed2'
BASE = HERE.parents[1]


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def save(name,value):
    with (HERE/name).open('x') as stream:
        json.dump(value,stream,indent=2)
        stream.write('\n')


def main():
    sources=[]
    def record_file(path,name):
        raw=path.read_bytes()
        with (HERE/name).open('xb') as stream:stream.write(raw)
        sources.append(dict(source=str(path),snapshot=name,sha256=sha(raw),bytes=len(raw)))
        return raw
    original=RUN/'driver/manifest.json'
    raw=original.read_bytes();driver=json.loads(raw)
    stage=next(row for row in driver['stages'] if row['stage']=='box3_prepare')
    begin,end=stage['begin'],stage['begin']+stage['elapsed_s']
    assert driver['cycles'][2]['status']=='failed' and len(driver['completed_boxes'])==2
    rows=[r for r in driver['records'] if begin<=r['wall_monotonic']<=end]
    projection=dict(records=rows,stages=[stage],cycle=driver['cycles'][2],
        completed_boxes=driver['completed_boxes'],root_terminal={k:driver.get(k) for k in ('outcome','reason','stop_classification','capture_complete','replay_possible')},source_sha256=sha(raw),source=str(original))
    save('driver_manifest.json',projection)
    journal=[]
    with (RUN/'runtime/prepare/boundaries.jsonl').open() as stream:
        for line in stream:
            row=json.loads(line)
            if begin<=row['monotonic_ns']/1e9<=end:journal.append(row)
    with (HERE/'boundaries.jsonl').open('x') as stream:
        for row in journal:stream.write(json.dumps(row,separators=(',',':'))+'\n')
    object_sources=[];stored=set()
    driver_wanted=lambda name: ('pickup_' in name or 'prepare_' in name
        or name.endswith(('detect_response.cdr','top_domain.cdr')))
    boundaries={'local_candidate_prefilter','local_prefilter','local_terminal',
        'certification_terminal','pickup_view_context_retained.json','pickup_view_prepare_request',
        'pickup_view_prepare_response','pickup_view_acquisition_response'}
    with zipfile.ZipFile(HERE/'payloads.zip','x',compression=zipfile.ZIP_DEFLATED,compresslevel=1) as archive:
        for group,directory,selected in (
            ('driver',RUN/'driver',[r for r in rows if driver_wanted(r['file'])]),
            ('journal',RUN/'runtime/prepare',[r for r in journal if r['boundary'] in boundaries])):
            for row in selected:
                if row['sha256'] in stored:continue
                packed=(directory/row['file']).read_bytes()
                assert sha(packed)==row.get('stored_sha256',row['sha256'])
                payload=gzip.decompress(packed) if row['file'].endswith('.gz') else packed
                assert sha(payload)==row['sha256'] and len(payload)==row['bytes']
                archive.writestr('objects/'+row['sha256'],payload)
                stored.add(row['sha256'])
                object_sources.append(dict(group=group,source=str(directory/row['file']),
                    sha256=row['sha256'],bytes=len(payload),source_stored_sha256=sha(packed)))
    run_manifest=json.loads(record_file(RUN/'manifest.json','run_manifest.json'))
    assert run_manifest['finished_monotonic_ns'] and run_manifest['capture_complete'] and not run_manifest['missing'] and not run_manifest['residuals_after']
    record_file(RUN/'runtime/launch.json','launch.json')
    bundle_path=BASE/'contract/dispatch_bundle.json';bundle_raw=bundle_path.read_bytes();bundle=json.loads(bundle_raw)
    workspace=Path(bundle['workspace'])
    files=['scripts/production/packing_diagnosis/evidence.py',
        'src/luggage_gazebo/luggage_gazebo/operation_pickup.py',
        'src/luggage_planning/luggage_planning/joint_operation/pickup_recovery.py',
        'src/luggage_planning/luggage_planning/joint_operation/pickup_observation.py',
        'src/luggage_planning/luggage_planning/joint_operation/contact_observation.py',
        'src/luggage_planning/luggage_planning/joint_operation/view_owner.py',
        'src/luggage_planning/luggage_planning/joint_operation/view_context.py',
        'src/luggage_planning/luggage_planning/joint_operation/preparation.py',
        'src/luggage_planning/luggage_planning/joint_operation/prepare_node.py',
        'src/luggage_planning/luggage_planning/joint_operation/search_schedule.py',
        'src/luggage_planning/luggage_planning/joint_operation/planner.py',
        'src/luggage_planning/luggage_planning/joint_operation/endpoints.py',
        'src/luggage_planning/luggage_planning/joint_operation/target_geometry_prefilter.py']
    (HERE/'sources').mkdir()
    for name in files:
        path=workspace/name;raw=path.read_bytes();assert sha(raw)==bundle['protected_files'][str(path)]
        record_file(path,'sources/'+path.name)
    save('capture.json',dict(schema='closed-seed2-box3-capture-v1',run=str(RUN),
        workspace=str(workspace),product_revision=bundle['product_revision'],
        dispatch_bundle_sha256=sha(bundle_raw),begin_host_s=begin,end_host_s=end,
        driver_source_sha256=projection['source_sha256'],journal_rows=len(journal),
        journal_boundary_counts=dict(Counter(r['boundary'] for r in journal)),
        objects=object_sources,sources=sources,
        scope='Closed box3 driver and journal only; no future sequence or online calls.',
        deduplication='Each unique raw SHA is copied and verified once; repeated journal SHA values refer to that archived object.'))
    print(json.dumps(dict(objects=len(stored),driver_rows=len(rows),journal_rows=len(journal),
        payload_zip_bytes=(HERE/'payloads.zip').stat().st_size)))


if __name__=='__main__':main()
