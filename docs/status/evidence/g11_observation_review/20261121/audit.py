"""Read-only G11 census. No ROS node, map mutation or product replay."""
import collections
import gzip
import hashlib
import json
import sqlite3
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import PrepareJointOperationV2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from uld_occ_observer.msg import UpdateReceipt
from uld_occ_observer.srv import ReadCells

ROOT = Path.cwd()
SOURCE = ROOT / 'docs/status/evidence/g11_connection_repair/20261121/claude_eval'
OUT = ROOT / 'docs/status/evidence/g11_observation_review/20261121'

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

prepare = SOURCE / 'coverage1/runtime/prepare'
rows = [json.loads(line) for line in (prepare / 'boundaries.jsonl').read_text().splitlines()]
response_file = prepare / next(row['file'] for row in rows if row['boundary'] == 'prepare_response')
response = deserialize_message(gzip.decompress(response_file.read_bytes()), PrepareJointOperationV2.Response)
trace = json.loads(response.trace_json)
admissions = [row for row in trace if row[0] == 'bound_placement_admission']
accounting = next(row[1] for row in trace if row[0] == 'candidate_accounting')
reasons = collections.Counter(row[2]['reason'] for row in admissions)
assert len(admissions) == accounting['branch_count'] == 352
assert sum(reasons.values()) == 352
assert len({row[1] for row in admissions}) == 352
inputs = admissions[0][2]['admission_inputs']
result = dict(
    source_response=str(response_file.relative_to(ROOT)), source_sha256=sha(response_file),
    source_boundaries_sha256=sha(prepare / 'boundaries.jsonl'),
    product_response=dict(success=response.success, reason=response.reason, elapsed_s=response.elapsed_s),
    candidate_accounting=dict(poses=accounting['pose_count'], positions=accounting['position_count'],
                              branches=accounting['branch_count'], statuses=accounting['branch_status_counts']),
    per_branch_admission_reasons=dict(reasons),
    boundary_counts=dict(collections.Counter(row['boundary'] for row in rows)),
    actual_envelope_evidence=dict(first_nominal_dimensions=admissions[0][2]['nominal_dimensions_wdh'],
                                  first_conservative_dimensions=admissions[0][2]['conservative_dimensions_wdh'],
                                  admission_input_fields=sorted(inputs),
                                  all_have_rehydration_inputs=all('admission_inputs' in row[2] for row in admissions)),
    map_display=dict(source_sha256=sha(SOURCE / 'g11_map_states.npy')),
    scope='read-only finite audit; no product, motion, scoring or map write',
)
map_states = np.load(SOURCE / 'g11_map_states.npy')
cell_rows = [row for row in rows if row['boundary'] == 'observer_read_cells_response']
pages = [deserialize_message(gzip.decompress((prepare / row['file']).read_bytes()), ReadCells.Response) for row in cell_rows]
wire_states = np.concatenate([np.asarray(page.states, dtype=np.uint8) for page in pages])
assert all(page.status == 'OK' for page in pages)
assert pages[-1].done and all(not page.done for page in pages[:-1])
assert wire_states.size == map_states.size and np.array_equal(wire_states.reshape(map_states.shape), map_states)
result['map_display']['matches_all_archived_read_cells_pages'] = True
result['map_display']['read_cells_pages'] = len(pages)
result['map_display']['snapshot_revisions'] = sorted({int(page.identity.map_revision) for page in pages})
result['map_display']['shape_zyx'] = list(map_states.shape)
result['map_display']['state_counts'] = {str(k): int(v) for k, v in zip(*np.unique(map_states, return_counts=True))}
active = map_states != 3
result['map_display']['active_free_fraction'] = float(np.count_nonzero(map_states == 1) / np.count_nonzero(active))
# Full columns use only active hull cells; compare with the renderer's all-z rule.
active_columns = active.any(axis=0)
full_free = np.all((map_states == 1) | ~active, axis=0) & active_columns
result['map_display']['all_active_cells_free_columns'] = int(full_free.sum())
result['map_display']['all_z_free_columns_renderer'] = int(np.all(map_states == 1, axis=0).sum())

receipt_stats = collections.defaultdict(collections.Counter)
cloud_samples, mask_samples, receipt_examples = [], [], []
for path in sorted((SOURCE / 'coverage1/sensor_window').glob('*.db3')):
    db = sqlite3.connect(f'file:{path}?mode=ro', uri=True)
    topics = {name: identifier for identifier, name in db.execute('select id,name from topics')}
    tid = topics.get('/uld_occ_observer/receipts')
    if tid:
        for _, data in db.execute('select timestamp,data from messages where topic_id=?', (tid,)):
            value = deserialize_message(data, UpdateReceipt)
            stat = receipt_stats[value.sensor_id]
            stat['samples'] += 1
            stat[value.status] += 1
            if value.status == 'INTEGRATED':
                stat['free_positive' if value.free_keys else 'free_zero'] += 1
                stat['free_keys_sum'] += value.free_keys
                stat['hit_keys_sum'] += value.hit_keys
                stat['changed_keys_sum'] += value.changed_keys
                if len(receipt_examples) < 4 or value.free_keys and not any(x['sensor_id'] == value.sensor_id and x['free_keys'] for x in receipt_examples):
                    receipt_examples.append(dict(sensor_id=value.sensor_id, stamp_ns=value.input_stamp_ns,
                                                 free_keys=value.free_keys, hit_keys=value.hit_keys,
                                                 changed_keys=value.changed_keys))
    if not cloud_samples and '/livox/lidar' in topics:
        row = db.execute('select timestamp,data from messages where topic_id=? order by timestamp limit 1', (topics['/livox/lidar'],)).fetchone()
        if row:
            t, data = row
            cloud = deserialize_message(data, PointCloud2)
            fields = {f.name: f for f in cloud.fields}
            dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                              'offsets': [fields[k].offset for k in ['x', 'y', 'z']], 'itemsize': cloud.point_step})
            assert not cloud.is_bigendian and all(fields[k].datatype == 7 for k in ['x', 'y', 'z'])
            array = np.ndarray((cloud.height, cloud.width), dtype=dtype, buffer=cloud.data,
                               strides=(cloud.row_step, cloud.point_step))
            xyz = np.column_stack([array[k].reshape(-1) for k in ['x', 'y', 'z']])
            finite = np.isfinite(xyz).all(axis=1)
            cloud_samples.append(dict(bag=str(path.relative_to(ROOT)), recorded_ns=t,
                                      acquisition_ns=cloud.header.stamp.sec*10**9+cloud.header.stamp.nanosec,
                                      data_sha256=hashlib.sha256(data).hexdigest(),
                                      frame=cloud.header.frame_id, width=cloud.width,height=cloud.height,
                                      points=len(xyz), finite=int(finite.sum()),
                                      nonfinite=int((~finite).sum()),
                                      finite_zero=int((finite & (xyz == 0).all(axis=1)).sum())))
    if len(mask_samples) < 3 and '/luggage/observation/self_mask_status' in topics:
        for _, data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp limit 20', (topics['/luggage/observation/self_mask_status'],)):
            text = deserialize_message(data, String).data
            if 'sensor=livox' in text or 'sensor=lidar' in text:
                mask_samples.append(text)
                if len(mask_samples) >= 3:
                    break
    db.close()
result['receipt_statistics'] = {sensor: dict(values) for sensor, values in receipt_stats.items()}
result['receipt_examples'] = receipt_examples
result['one_raw_lidar_sample'] = cloud_samples
result['mask_samples'] = mask_samples
result['reported_ray_sum_check'] = dict(total=11520, reported_parts=[6250,353,5270],
                                      sum=6250+353+5270, balanced=False,
                                      note='reported parts overlap or refer to different frames/stages; do not infer a 46% free-space gain')
(OUT / 'audit.json').write_text(json.dumps(result, indent=2)+'\n')
print(json.dumps({key: result[key] for key in ['per_branch_admission_reasons','candidate_accounting','receipt_statistics','one_raw_lidar_sample']},indent=2))
