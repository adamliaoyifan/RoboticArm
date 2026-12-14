"""The replay CLI fetches an independent live source before dispatch."""
import importlib.util
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from uld_occ_observer.srv import GetValidity
from test_placement_prior_requests import placement_source

ROOT=Path(__file__).resolve().parents[3]
SCRIPT=ROOT/'scripts'/'placement_prior'/'hardware_place_replay.py'


def load_cli():
    spec=importlib.util.spec_from_file_location('hardware_place_replay_cli',SCRIPT)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


RECEIPT={'map_owner':{'backend':'observer','geometry_file':'g.json','config_file':'c.yaml'}}


def test_receipt_requires_observer_owner():
    cli=load_cli()
    with pytest.raises(ValueError,match='OBSERVER_MAP_OWNER_RECEIPT_REQUIRED'):
        cli.map_owner_from_receipt({})
    with pytest.raises(ValueError,match='OBSERVER_MAP_OWNER_RECEIPT_REQUIRED'):
        cli.map_owner_from_receipt({'map_owner':{'backend':'grid_g','geometry_file':'g','config_file':'c'}})
    loaded={}
    def load(geometry,config):
        loaded.update(geometry=geometry,config=config)
        return 'configuration'
    assert cli.map_owner_from_receipt(RECEIPT,load=load)=='configuration'
    assert loaded=={'geometry':'g.json','config':'c.yaml'}


def test_fetch_captures_independent_live_source():
    cli=load_cli()
    source=placement_source(SimpleNamespace(identity=SimpleNamespace(scene_revision='rev'),
        geometry_hash='hull',map_revision=9))
    class Port:
        def __init__(self):self.kwargs=None
        def capture(self,**kwargs):
            self.kwargs=kwargs
            return SimpleNamespace(source=source)
    class Node:
        def create_client(self,service,name):
            assert service is GetValidity and name=='/uld_occ_observer/get_validity'
            return SimpleNamespace(srv_name=name)
    port=Port()
    def call(client,request,deadline):
        assert deadline-time.monotonic()>0
        return SimpleNamespace(epoch=3)
    result=cli.fetch_live_map_source(Node(),call,'configuration',
        scene_revision='rev',deadline_s=5.,port=port)
    assert result is source
    assert port.kwargs['scene_revision']=='rev'
    assert port.kwargs['expected_epoch']=='3'
    assert port.kwargs['expected_revision'] is None
    assert port.kwargs['require_latest'] is False
    assert port.kwargs['request_id']=='hardware_place_replay_live_source'
    assert isinstance(port.kwargs['deadline'],float)


def test_fetch_refuses_unavailable_epoch_and_cli_forwards_the_source():
    cli=load_cli()
    class Node:
        def create_client(self,service,name):
            return SimpleNamespace(srv_name=name)
    with pytest.raises(ValueError,match='OBSERVER_EPOCH_UNAVAILABLE'):
        cli.fetch_live_map_source(Node(),lambda *unused:SimpleNamespace(epoch=None),
            'configuration',scene_revision='rev',port=object())
    text=SCRIPT.read_text()
    assert 'live_map_source=live_source' in text
