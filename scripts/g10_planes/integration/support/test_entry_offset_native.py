"""Isolated optional offset. Each sign runs in a separate fresh native stack."""
import os

import pytest

from g10_planes.integration.support.entry_campaign import run_offset
from g10_planes.integration.support.held_scene import s20_model
from g10_planes.integration.support.rest_check import isolated_checks

ENABLED = os.getenv('HELD_RUN') == 'entry_offset'
if ENABLED:
    from test_joint_operation_endpoints_native import native_stack


@pytest.mark.skipif(not ENABLED, reason='dedicated pre-pick trial')
@pytest.mark.parametrize('native_stack', [s20_model() if ENABLED else None], indirect=True, ids=['S20'])
def test_offset(native_stack):
    with isolated_checks(native_stack) as native:
        row = run_offset(native, int(os.environ['ENTRY_W_MM']))
        assert row['complete'] and row['release_count'] == 1, row
        assert row['prepare_s'] <= 35 and row['verify_s'] <= 2 and row['wall_s'] <= 95
