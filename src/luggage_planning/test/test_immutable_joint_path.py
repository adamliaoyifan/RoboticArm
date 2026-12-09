"""Exact compact connection storage and public serialization boundaries."""
from dataclasses import asdict, replace
import json
import math
import struct

import pytest

from luggage_planning.joint_operation.connection import GeometricConnection
from luggage_planning.joint_operation.immutable_joint_path import ImmutableJointPath
from luggage_planning.joint_operation.search_keys import exact_value


def test_owned_immutable_binary64_and_exact_winding():
    rows = [[-0.0, math.tau, -math.tau, 1e-200, 0.1, 3.0]]
    path = ImmutableJointPath(rows)
    expected = struct.pack('=6d', *rows[0])
    rows[0][1] = 0
    assert path.buffer == expected
    assert path.nbytes == 48
    assert memoryview(path.buffer).readonly
    with pytest.raises(TypeError):
        memoryview(path.buffer)[0] = 1
    with pytest.raises(AttributeError):
        path._buffer = b''
    with pytest.raises(AttributeError):
        del path._buffer
    assert math.copysign(1, path[0][0]) == -1
    assert path[-1][1] == math.tau


def test_connection_sharing_tuple_semantics_and_serialization():
    rows = ((0.0,) * 6, (1.0,) * 6)
    connection = GeometricConnection(True, True, 'OK', rows, 2)
    path = connection.positions
    assert isinstance(path, ImmutableJointPath)
    assert replace(connection, reason='REUSED').positions is path
    assert path == rows and rows == path
    assert path[::-1] == rows[::-1]
    assert path + rows == rows + path == rows + rows
    assert hash(path) == hash(rows)
    assert exact_value(path) == exact_value(rows)
    assert asdict(connection)['positions'] == rows
    assert json.loads(json.dumps(asdict(connection)))['positions'] == [list(row) for row in rows]
    assert not GeometricConnection(False, False, 'MISS').positions
