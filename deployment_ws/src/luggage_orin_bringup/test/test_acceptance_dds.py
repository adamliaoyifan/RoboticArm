"""Check real Humble/Jazzy contexts with conflicting inherited DDS settings."""
import os
from pathlib import Path
import subprocess

import pytest

SCRIPTS = Path(__file__).resolve().parents[3] / 'scripts'


@pytest.mark.parametrize('domain', [None, '174'])
def test_acceptance_dds(domain):
    env = dict(os.environ, RMW_IMPLEMENTATION='rmw_missing', ROS_LOCALHOST_ONLY='1',
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_DISCOVERY_SERVER='invalid',
               FASTRTPS_DEFAULT_PROFILES_FILE='/missing.xml', FASTDDS_BUILTIN_TRANSPORTS='NONE')
    env.pop('ROS_DOMAIN_ID', None)
    if domain:
        env['ROS_DOMAIN_ID'] = domain
    result = subprocess.run([SCRIPTS / 'acceptance.sh', 'dds'], env=env, check=True,
                            text=True, capture_output=True, timeout=15)
    assert f"ROS_DOMAIN_ID={domain or '7'}" in result.stdout.splitlines()
    assert 'RMW_IMPLEMENTATION=rmw_fastrtps_cpp' in result.stdout
    assert 'discovery=SUBNET' in result.stdout
    assert 'ERROR' not in result.stderr
