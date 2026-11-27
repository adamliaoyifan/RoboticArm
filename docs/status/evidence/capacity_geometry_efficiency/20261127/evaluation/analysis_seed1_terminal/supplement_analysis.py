#!/usr/bin/env python3
"""Resolve archived acquisition equality and probe-to-placement relationships."""
from collections import Counter,defaultdict
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time
import traceback
import zipfile

sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parent


def sha(raw):return hashlib.sha256(raw).hexdigest()


def canonical(value):
    if hasattr(value,'get_fields_and_field_types'):
        return {name:canonical(getattr(value,name)) for name in value.get_fields_and_field_types()}
    if hasattr(value,'tolist'):return canonical(value.tolist())
    if isinstance(value,(list,tuple)):return [canonical(v) for v in value]
    return value


def main():
    output=HERE/(sys.argv[1] if len(sys.argv)>1 else 'supplement.json')
    logpath=HERE/(sys.argv[2] if len(sys.argv)>2 else 'attempt_supplement.json')
    if output.exists() or logpath.exists():raise ValueError('NEW_OUTPUT_REQUIRED')
    began=time.monotonic();log=dict(status='running',inputs={})
    try:
        for name in ('payloads.zip','driver_manifest.json','boundaries.jsonl','sources/evidence.py','supplement_analysis.py'):
            log['inputs'][name]=sha((HERE/name).read_bytes())
        spec=importlib.util.spec_from_file_location('terminal_supplement_decoder',HERE/'sources/evidence.py')
        e=importlib.util.module_from_spec(spec);spec.loader.exec_module(e)
        z=zipfile.ZipFile(HERE/'payloads.zip')
        journal=[json.loads(line) for line in (HERE/'boundaries.jsonl').read_bytes().splitlines()]
        driver=json.loads((HERE/'driver_manifest.json').read_bytes())
        row=next(r for r in driver['records'] if r['file'].endswith('_prepare_response.cdr'))
        response=e.decode(z.read('objects/'+row['sha256']),row['ros_type'])
        probes=response.unresolved_contacts;trace=json.loads(response.trace_json)
        requestrow=next(r for r in driver['records'] if r['file'].endswith('_prepare_request.cdr'))
        request=e.decode(z.read('objects/'+requestrow['sha256']),requestrow['ros_type'])
        groups=defaultdict(list)
        for probe in probes:
            physical={name:canonical(getattr(probe,name)) for name in ('domain_sha256','contact_model_hash',
                'center_uv_top_m','yaw_rad','footprint_uv_top_m','unproven_cell_count')}
            key=sha(json.dumps(physical,sort_keys=True,separators=(',',':')).encode())
            groups[key].append(dict(query_id=probe.query_id,placement_slot_id=probe.placement_slot_id,
                physical_probe=physical,placement=canonical(probe.placement)))
        probe_groups=[]
        for key,members in groups.items():
            placements={sha(json.dumps(m['placement'],sort_keys=True,separators=(',',':')).encode()) for m in members}
            # Placement.identity also carries request metadata. Explicit pose values
            # distinguish physical targets independently of each query label.
            probe_groups.append(dict(physical_signature=key,query_count=len(members),
                unique_placement_messages=len(placements),physical_probe=members[0]['physical_probe'],
                queries=[{k:v for k,v in m.items() if k!='physical_probe'} for m in members]))
        from luggage_msgs.srv import GetPickupViewEvidenceV2
        acquisitions=[r for r in journal if r['boundary']=='pickup_view_acquisition_response']
        unique={r['sha256']:r for r in acquisitions};first=None;records=[]
        for key,row in unique.items():
            payload=z.read('objects/'+key);assert sha(payload)==key
            message=e.decode(payload,GetPickupViewEvidenceV2.Response)
            if first is None:first=message
            records.append(dict(raw_sha256=key,all_decoded_fields_equal_first=bool(message==first),
                evidence_sha256=message.view.evidence_sha256,
                depth_bytes_sha256=sha(bytes(message.view.depth_mm.data)),
                mask_bytes_sha256=sha(bytes(message.view.instance_region.data)),
                rgb_bytes_sha256=sha(bytes(message.view.rgb.data))))
        assert all(r['all_decoded_fields_equal_first'] for r in records)
        assert len({r['evidence_sha256'] for r in records})==1
        # No global no-gap claim follows: the negative decision is keyed to this
        # exact acquisition and physical probe, not a placement or future view.
        raw_counter=Counter(r['sha256'] for r in acquisitions)
        root_times=[r for r in trace if r[0]=='timing_interval' and r[1]=='root']
        search_finished=next(r[1] for r in trace if r[0]=='search_finished')
        search_phases=[r for r in trace if r[0]=='search_phase']
        result=dict(schema='seed1-terminal-probe-acquisition-detail-v1',
            initial_prepare_request_id=request.request_id,
            physical_probe_groups=probe_groups,
            acquisitions=dict(requests=len(acquisitions),unique_raw_sha256=len(records),
                all_unique_decoded_responses_field_equal=True,
                evidence_sha256=records[0]['evidence_sha256'],unique_depth_data_hashes=len({r['depth_bytes_sha256'] for r in records}),
                unique_mask_data_hashes=len({r['mask_bytes_sha256'] for r in records}),
                unique_rgb_data_hashes=len({r['rgb_bytes_sha256'] for r in records}),
                raw_sha_counts=dict(raw_counter),unique_messages=records,
                interpretation='Complete decoded Response fields equal despite distinct CDR byte hashes; the reason for byte differences is not established.'),
            terminal_boundaries=dict(root_timing_intervals=root_times,
                search_finished_host_s=search_finished,search_phases=search_phases,
                upper_search_deadline_host_s=search_phases[-1][3],
                search_end_minus_upper_deadline_s=search_finished-search_phases[-1][3],
                server_reported_elapsed_s=response.elapsed_s,
                server_elapsed_minus_requested_budget_s=response.elapsed_s-request.budget_s,
                driver_request_to_search_end_s=search_finished-requestrow['wall_monotonic'],
                search_end_to_driver_response_s=next(r['wall_monotonic'] for r in driver['records'] if r['file'].endswith('_prepare_response.cdr'))-search_finished),
            source_hashes=log['inputs'])
        with output.open('x') as stream:json.dump(result,stream,indent=2);stream.write('\n')
        log.update(status='pass',output=output.name,output_sha256=sha(output.read_bytes()))
        print(json.dumps(dict(groups=[dict(queries=g['query_count'],placements=g['unique_placement_messages']) for g in probe_groups],
            acquisition_evidence=result['acquisitions']['evidence_sha256'],
            upper_deadline_overrun=result['terminal_boundaries']['search_end_minus_upper_deadline_s'],
            server_elapsed_over_budget=result['terminal_boundaries']['server_elapsed_minus_requested_budget_s']),indent=2))
    except Exception:
        log.update(status='failed',traceback=traceback.format_exc());raise
    finally:
        log['elapsed_host_s']=time.monotonic()-began
        with logpath.open('x') as stream:json.dump(log,stream,indent=2);stream.write('\n')


if __name__=='__main__':main()
