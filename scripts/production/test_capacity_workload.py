"""Freeze and replay workload identity without injecting nominal geometry online."""
import importlib.util
import json
from pathlib import Path

import pytest
import yaml

from luggage_gazebo.operation_workload import failure_classification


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


@pytest.mark.parametrize('reason,expected',[
    ('PREPARE:SEARCH_INCOMPLETE','search_incomplete'),
    ('EXECUTE:STOPPED:CURRENT_SOURCE_REFUSED','execution_failed'),
    ('PLACE_CANDIDATE_EXHAUSTED','unclassified_failure')])
def test_failure_does_not_invent_geometric_capacity(reason,expected):
    assert failure_classification(reason)==expected
