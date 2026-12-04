import pytest

from luggage_planning.joint_operation.connection_configuration import ConnectionConfiguration


def test_default_preserves_legacy_uncontrolled_rng_and_one_memory_allowance():
    selection=ConnectionConfiguration()
    assert selection.backend=='legacy' and selection.interface=='v2' and selection.routing=='ordered'
    assert 'connection_random_seed' not in selection.native_parameters
    assert selection.partition_bytes(256*1024**2)==(256*1024**2,0)


@pytest.mark.parametrize('values',[
    dict(backend='unknown'),dict(interface='unknown'),dict(backend='rrt_connect'),
    dict(interface='v3'),dict(reuse_graph=True),dict(routing='aperture_mixture'),
    dict(backend='rrt_connect',interface='v3',random_seed=1,reuse_graph=True),
    dict(random_seed=True),dict(direct_check=1),dict(random_seed=-1)])
def test_invalid_or_unsupported_modes_are_explicitly_refused(values):
    with pytest.raises(ValueError):
        ConnectionConfiguration(**values)


def test_graph_and_result_caches_partition_the_same_request_allowance():
    selection=ConnectionConfiguration(backend='lazy_prm',interface='v3',random_seed=7,reuse_graph=True,
                                      routing='aperture_mixture')
    results,native=selection.partition_bytes(256*1024**2)
    assert (results,native)==(192*1024**2,64*1024**2)
    assert results+native==256*1024**2
    assert selection.native_parameters['connection_random_seed']==7
    with pytest.raises(ValueError):
        selection.partition_bytes(1024)
