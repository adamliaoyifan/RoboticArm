"""Non-scored, byte-preserved sparse/dense certification latency measurement."""
import gzip
import json
import math
from pathlib import Path
import time
from .evidence import EvidenceStore, atomic_json, sha256
from .native_runtime import NativeCertificateRuntime


def measure(matrix, evidence, baseline_prefix, *, repetitions=10):
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_msgs.srv import ValidateRouteV2
    root = Path(evidence)
    root.mkdir(parents=True, exist_ok=False)
    gen2 = Path(matrix['singles'][0]['folder']).parent.parent
    cases = [
        ('sparse', gen2/'g2r/inputs03_seed0/self_collision', 'certificate_request.cdr.gz',
         gen2/'g2r/inputs03_seed0/self_collision'),
        ('dense', gen2/'g1r/history01/B_attempt01_box06/certificate', 'request.cdr.gz',
         gen2/'g1r/history01'),
    ]
    rows = []
    for label, source, filename, model_folder in cases:
        raw = gzip.decompress((source/filename).read_bytes())
        request = deserialize_message(raw, ValidateRouteV2.Request)
        xml, srdf = (model_folder/'model.urdf').read_text(), (model_folder/'model.srdf').read_text()
        source_inventory = dict(path=str(source/filename), sha256=sha256(raw),
                                model_sha256=sha256((xml+srdf).encode()),
                                world_counts=[len(s.world.collision_objects) for s in request.load_state_scenes],
                                sample_count=sum(leg.n_samples for leg in request.legs))
        atomic_json(root/(label+'_source.json'), source_inventory)
        with NativeCertificateRuntime(baseline_prefix, root/(label+'_runtime'), xml, srdf) as runtime:
            for index in range(repetitions):
                box = EvidenceStore(root/f'{label}_{index:02d}')
                # Preserve incoming raw bytes and newly serialized service boundary separately.
                box.cdr('archived_request.cdr', raw)
                start = time.monotonic()
                sent = serialize_message(request)
                response, rpc_s = runtime.call(request, timeout_s=30.)
                response_start = time.monotonic()
                received = serialize_message(response)
                response_s = time.monotonic()-response_start
                total_s = time.monotonic()-start
                box.cdr('request.cdr', sent); box.cdr('response.cdr', received)
                record = dict(case=label, index=index, first_call=index==0, rpc_s=rpc_s,
                              response_serialization_s=response_s, total_s=total_s,
                              all_valid=response.all_valid, result=response.result,
                              model_sha256=response.model_sha256,
                              native_service_s=response.service_time_ns*1e-9,
                              certificate_id=sha256(sent+received), source=source_inventory)
                box.finish(record); rows.append(record)
                if not response.all_valid or response.result != 0 or response.model_sha256 != source_inventory['model_sha256']:
                    atomic_json(root/'failed.json', record)
                    raise RuntimeError('LATENCY_WITNESS_NOT_VALID')
    def p95(values):
        return sorted(values)[math.ceil(.95*len(values))-1]
    cert = p95([r['rpc_s'] for r in rows])
    response = max(.05, p95([r['response_serialization_s'] for r in rows]))
    result = dict(schema='certification-reserve-v1', samples=rows,
                  per_scene={case:dict(n=sum(r['case']==case for r in rows),
                    p95_s=p95([r['rpc_s'] for r in rows if r['case']==case]),
                    maximum_s=max(r['rpc_s'] for r in rows if r['case']==case)) for case in ['sparse','dense']},
                  certificate_p95_s=cert, response_reserve_s=response,
                  reserve_s=cert*1.20+response,
                  rule='nearest-rank p95, 20% certificate headroom plus max(50ms, measured response p95); finite-sample estimate, not a bound',
                  scoring=False, workers_active_during_certificate=0)
    # Reserve must cover each measured scene class, even if sample counts later differ.
    result['reserve_s']=max(v['p95_s'] for v in result['per_scene'].values())*1.20+response
    result['fits_10s']=result['reserve_s']<10.
    atomic_json(root/'result.json', result)
    return result
