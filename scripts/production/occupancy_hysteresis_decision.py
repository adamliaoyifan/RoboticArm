"""Compute the explicit default-adoption AND gate from fixed-input metrics."""
import json
from occupancy_hysteresis_replay import OUT, MODELS, write_json


def main():
    box=json.loads((OUT/'three_box.json').read_text())
    run=json.loads((OUT/'run03.json').read_text())
    clear=json.loads((OUT/'saturated_clear.json').read_text())
    bags={name:json.loads((OUT/name/'ablation.json').read_text()) for name in ('teleop_jerk5','teleop_jerk6')}
    result={}
    for name in MODELS:
        gates={
            'door_zero_flips_occupied':box[name]['target_window_flips']==0 and box[name]['window_all_occupied'],
            'run03_no_regression':run[name]['matched_columns']>=max(176,run['M0']['matched_columns']),
            'saturated_clears_within_15':clear[name]['ends_free'] and clear[name]['clear_frames']<=15,
            'run03_repeat_sha_equal':run[name]['repeat_equal'],
        }
        for bag,rows in bags.items():
            for stage in ('peak','end') if bag.endswith('5') else ('end',):
                row,baseline=rows[name][stage],rows['M0'][stage]
                prefix=f'{bag}_{stage}_'
                evaluated=row['all_rois_evaluated'] and baseline['all_rois_evaluated']
                gates[prefix+'sample_coverage']=evaluated
                gates[prefix+'under_box_zero']=row['under_box_unknown_to_occupied']==0
                gates[prefix+'holes_no_worse']=evaluated and row['cavity_or_drop_ratio_mean']<=baseline['cavity_or_drop_ratio_mean']
                gates[prefix+'spikes_within_5pct']=row['spikes_sum']<=baseline['spikes_sum']*1.05
                gates[prefix+'aisle_no_worse']=row['aisle_new_occupied_columns']==0
                gates[prefix+'receipt_keys_match']=rows[name]['receipt_key_matches']==rows[name]['frames']
        result[name]=dict(gates=gates,all_pass=all(gates.values()),failed=[k for k,v in gates.items() if not v])
    eligible=[name for name in MODELS if name!='M0' and result[name]['all_pass']]
    write_json(OUT/'decision.json',dict(models=result,eligible=eligible,default='M0' if not eligible else eligible[0]))
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
