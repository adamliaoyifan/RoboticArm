"""New expected-ID judgement; preserves original raw run and old judgement."""
import hashlib,json
from pathlib import Path
base=Path(__file__).resolve().parent
old=base/'regression01/summary.json'
record=json.loads(old.read_text())
prefix='src.luggage_gazebo.test.test_operation_sim_driver::test_required_readiness_reads_actual_prepare_activation_before_other_work'
new_ids={prefix+'['+value+']' for value in (
 'False-current-qualified-ATLAS_REQUIRED_NOT_ACTIVE','True-current-qualified-next-stage',
 'True-current-unqualified-ATLAS_REQUIRED_NOT_ACTIVE','True-old-qualified-ATLAS_ACTIVATION_IDENTITY_MISMATCH')}
assert record['exit_code']==0 and record['missing']==[] and record['duplicate_count']==0 and record['nonpassing']==[]
assert set(record['extra'])==new_ids and record['actual_count']==record['expected_count']+len(new_ids)==459
output=dict(schema='g12-regression-rejudgment-v1',passed=True,raw_test_exit_code=0,expected_count=459,
 original_expected_count=455,added_ids=sorted(new_ids),original_verdict_unchanged=record['passed'],
 original_summary_sha256=hashlib.sha256(old.read_bytes()).hexdigest(),
 regression_xml_sha256=hashlib.sha256((base/'regression01/regression.xml').read_bytes()).hexdigest(),
 reason='Versioned expected set: original 455 plus four declared required-activation controls; no missing/failing/skipped IDs. No test rerun.')
with (base/'regression_rejudgment01.json').open('x') as stream:json.dump(output,stream,indent=2)
print(json.dumps(output))
