"""Replay archived exact contact predicates, not omitted historical target ordering."""
from dataclasses import asdict
import gzip
import hashlib
import json
from pathlib import Path
import statistics
import sys
import time

from rclpy.serialization import deserialize_message
from luggage_msgs.msg import SuctionTopDomainV2
from luggage_msgs.srv import EvaluateFrozenSuctionV2
from luggage_description.suction_contact_model import load_suction_contact_model
from luggage_perception.ros_suction_domain import domain_from_message
from luggage_perception.observed_contact_footprint import check_observed_contact_footprint
from luggage_planning.joint_operation.contact_observation import contact_matrix
from luggage_planning.joint_operation.contact_search import ContactSearchCache

source, model_file, output = map(Path, sys.argv[1:])
output.mkdir(parents=True, exist_ok=False)
rows = [json.loads(line) for line in (source/'boundaries.jsonl').read_text().splitlines()]
inputs = []
def read(row, message_type):
    stored = (source/row['file']).read_bytes()
    assert hashlib.sha256(stored).hexdigest() == row['stored_sha256']
    raw = gzip.decompress(stored)
    assert hashlib.sha256(raw).hexdigest() == row['sha256']
    inputs.append(row)
    (output/row['file']).write_bytes(stored)
    return deserialize_message(raw, message_type)

domain = domain_from_message(read(next(r for r in rows if r['boundary']=='domain_admission_input'), SuctionTopDomainV2))
model = load_suction_contact_model(str(model_file))
assert model.identity_hash == domain.contact_model_hash
(output/'model.yaml').write_bytes(model_file.read_bytes())
queries = []
for row in rows:
    if row['boundary'] == 'quality_frozen_request':
        request = read(row, EvaluateFrozenSuctionV2.Request)
        assert request.binding.domain_sha256 == domain.digest()
        queries.extend((q.query_id, tuple(float(v) for v in q.center_uv_top_m), q.yaw_rad) for q in request.queries)
results = []
expected = None
for repetition in range(3):
    for cached in ([False, True] if repetition%2==0 else [True, False]):
        cache = ContactSearchCache() if cached else None
        start = time.perf_counter()
        answers = []
        for _, point, yaw in queries:
            answers.append(cache.bind(domain, model, yaw).coverage(point) if cached else
                check_observed_contact_footprint(domain, model, contact_matrix(domain, point, yaw)))
        elapsed = time.perf_counter()-start
        if expected is None:
            expected = answers
        assert answers == expected
        results.append(dict(repetition=repetition, cached=cached, elapsed_s=elapsed,
            attempted_predicates=len(queries), stats=cache.stats() if cache else None))
medians = {str(cached): statistics.median(r['elapsed_s'] for r in results if r['cached']==cached)
    for cached in (False, True)}
summary = dict(source=str(source), domain_sha256=domain.digest(), shape=domain.shape,
    model_hash=model.identity_hash, queries=len(queries), unique_predicates=len(set((point,yaw) for _,point,yaw in queries)),
    paired_repetitions=3, parity=True, median_seconds=medians, ratio=medians['True']/medians['False'],
    results=results, predicates=[dict(query_id=q[0], center=q[1], yaw=q[2], result=asdict(result)) for q,result in zip(queries, expected)],
    scope='Archived GEN8 seed1 exact requested contact containment only; no quality permissions fabricated.',
    proposal_ordering='not_evaluated: archived frozen queries omit original desired tool hint and target ordering inputs',
    inputs=inputs)
(output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
print(json.dumps({k:v for k,v in summary.items() if k not in ('inputs','predicates','results')}, indent=2))
