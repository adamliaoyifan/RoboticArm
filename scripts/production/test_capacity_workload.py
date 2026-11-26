"""Freeze and replay workload identity without injecting nominal geometry online."""
import importlib.util
import json
from pathlib import Path

import pytest
import yaml
from collections import Counter

from luggage_gazebo.operation_workload import failure_classification


def test_capacity_resource_stop_is_preserved_and_never_called_a_full_bin(tmp_path):
    from luggage_gazebo.operation_workload import require_capacity_resource_headroom
    records=[]
    record=lambda *args:records.append(args)
    require_capacity_resource_headroom(tmp_path/'runtime',record)
    (tmp_path/'metrics').mkdir()
    raw=b'{"reason":"CAPACITY_RESOURCE_LIMIT","run_bytes":123}'
    (tmp_path/'metrics/boundary_stop.json').write_bytes(raw)
    with pytest.raises(RuntimeError,match='CAPACITY_RESOURCE_LIMIT'):
        require_capacity_resource_headroom(tmp_path/'runtime',record)
    assert records==[('capacity_resource_stop.json',raw)]
    assert failure_classification('CAPACITY_RESOURCE_LIMIT')=='resource_limit'


def load(name):
    spec=importlib.util.spec_from_file_location(name,Path(__file__).with_name(name+'.py'))
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def test_capacity_replays_same_catalog_sequence_and_preserves_runtime(tmp_path):
    module=load('freeze_capacity_workload')
    profile=tmp_path/'source.yaml'
    profile.write_text('runtime:\n  planning_pipeline: joint_operation\nspawner:\n  visual_kind: mesh\n')
    catalog=module.default_box_catalog_path()
    one=module.freeze_workload(profile,catalog,tmp_path/'one',seed=0)
    two=module.freeze_workload(profile,catalog,tmp_path/'two',seed=0)
    other=module.freeze_workload(profile,catalog,tmp_path/'other',seed=1)
    assert one['boxes']==two['boxes'] and one['boxes']!=other['boxes']
    assert len(one['boxes'])==64 and len(set(row['catalog_id'] for row in one['boxes']))>1
    frozen=yaml.safe_load((tmp_path/'one/profile.yaml').read_text())
    assert frozen['runtime']=={'planning_pipeline':'joint_operation'}
    assert frozen['spawner']['sequence_ids']==[row['catalog_id'] for row in one['boxes']]
    assert Path(frozen['spawner']['box_catalog_config']).read_bytes()==Path(catalog).read_bytes()
    assert json.loads((tmp_path/'one/manifest.json').read_text())==one
    with pytest.raises(FileExistsError):module.freeze_workload(profile,catalog,tmp_path/'one',seed=0)


def test_capacity_command_budget_and_terminal_cap_have_same_count():
    runner=load('simulation')
    command=runner.client_command('/run','/evidence',start=True,box_count=64)
    assert command[command.index('--box-count')+1]=='64'
    assert '--box-count' not in runner.client_command('/run','/evidence',box_count=64)
    assert runner.client_timeout_s(start=True,box_count=64)==64*900.
    assert runner.final_result(dict(capture_complete=True,residuals_after=[]),0,
        start=True,three_box=False,box_count=64)==('BOX_LIMIT_REACHED',0)


def test_exploration_profile_preserves_prefix_safety_and_expands_outer_timeout(tmp_path):
    module=load('freeze_capacity_workload')
    profile=tmp_path/'source.yaml'
    profile.write_text('runtime:\n  operation_o_sources: rgbd_lidar\n  operation_connection_max_edge_s: 5.0\nspawner:\n  sequence_ids: [carryon, large, standard]\n')
    result=module.freeze_workload(profile,module.default_box_catalog_path(),tmp_path/'new',
        seed=1,count=64,prefix_profile=profile,exploration_budgets=True)
    frozen=yaml.safe_load((tmp_path/'new/profile.yaml').read_text())
    assert frozen['spawner']['sequence_ids'][:3]==['carryon','large','standard']
    assert len(frozen['spawner']['sequence_ids'])==64 and result['prefix_count']==3
    runtime=frozen['runtime']
    assert runtime['operation_o_sources']=='rgbd_lidar'
    assert runtime['operation_connection_max_edge_s']==5.
    assert (runtime['operation_candidate_limit'],runtime['operation_max_native_candidates'],
        runtime['operation_max_branch_attempts'])==(32,64,32)
    runner=load('simulation')
    assert runner.client_timeout_s(start=True,box_count=64,
        preparation_budget_s=runtime['operation_prepare_budget_s'],
        execution_budget_s=runtime['operation_execution_budget_s'])==64*2400.
    assert runner.client_timeout_s(start=True,driver_timeout_s=43200.,box_count=64,
        preparation_budget_s=1200.,execution_budget_s=1200.)==43200.


def test_balanced_campaign_has_same_mix_but_different_orders(tmp_path):
    module=load('freeze_capacity_workload')
    profile=tmp_path/'profile.yaml'
    profile.write_text('runtime:\n  planning_pipeline: joint_operation\n')
    ids=['inch20','carryon','inch28','standard','large']
    manifests=[module.freeze_workload(profile,module.default_box_catalog_path(),
        tmp_path/str(seed),seed=seed,count=30,balanced_ids=ids) for seed in range(3)]
    orders=[tuple(row['catalog_id'] for row in m['boxes']) for m in manifests]
    assert len(set(orders))==3
    for order in orders:assert Counter(order)=={identifier:6 for identifier in ids}
    repeated=module.freeze_workload(profile,module.default_box_catalog_path(),
        tmp_path/'repeat',seed=0,count=30,balanced_ids=ids)
    assert repeated['boxes']==manifests[0]['boxes']
    for bad in (['missing'],['carryon','carryon'],ids[:4]):
        with pytest.raises(ValueError):
            module.freeze_workload(profile,module.default_box_catalog_path(),
                tmp_path/'invalid',seed=0,count=30,balanced_ids=bad)


@pytest.mark.parametrize('reason,expected',[
    ('PREPARE:SEARCH_INCOMPLETE','search_incomplete'),
    ('OPERATION_EVIDENCE_BUDGET_EXHAUSTED','diagnostic_capture_exhausted'),
    ('OBSERVATION_TIMEOUT','observation_insufficient'),
    ('EXECUTE:STOPPED:CURRENT_SOURCE_REFUSED','execution_failed'),
    ('PLACE_CANDIDATE_EXHAUSTED','unclassified_failure')])
def test_failure_does_not_invent_geometric_capacity(reason,expected):
    assert failure_classification(reason)==expected
