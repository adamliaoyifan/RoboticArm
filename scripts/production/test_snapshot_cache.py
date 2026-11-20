"""Installed native byte retention -> actual SQLite readiness consumer.

Fixtures share immutable native payloads and write timestamp-only SQLite
indexes; these controls do not claim DDS or full recorder throughput coverage.
"""
import hashlib
import json
import os
from pathlib import Path
import sqlite3
import subprocess

import pytest

from capture_readiness import recorded_history
from simulation import sensor_capture_topics, sensor_recorder_command


@pytest.fixture(scope='module')
def native_cache(tmp_path_factory):
    folder = tmp_path_factory.mktemp('native_snapshot_cache')
    binary = folder/'control'
    command = ['/usr/bin/g++', '-std=c++17', str(Path(__file__).with_name('snapshot_cache_control.cpp')),
        '-I/opt/ros/humble/include/rosbag2_cpp', '-I/opt/ros/humble/include/rosbag2_storage',
        '-I/opt/ros/humble/include/rcutils', '-I/opt/ros/humble/include/rcpputils',
        '-L/opt/ros/humble/lib', '-lrosbag2_cpp', '-lrcutils', '-o', str(binary)]
    result = subprocess.run(command, capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    return binary, command


@pytest.mark.parametrize('damage', ['healthy', 'old_capacity', 'missing_topic', 'gap'])
def test_native_cache_bytes_decide_real_history_gate(tmp_path, native_cache, damage):
    binary, compiler = native_cache
    command = sensor_recorder_command(tmp_path, sensor_capture_topics(observation_sources='rgbd_lidar'))
    capacity = int(command[command.index('--max-cache-size')+1])
    if damage == 'old_capacity':
        capacity = 512*1024**2
    native = subprocess.run([str(binary), str(capacity)], capture_output=True, text=True, timeout=10)
    assert native.returncode == 0, native.stderr
    result = json.loads(native.stdout)
    assert sum(row[2] for row in result['rows']) <= capacity
    folder = tmp_path/'sensor_window'
    folder.mkdir()
    with sqlite3.connect(folder/'control.db3') as db:
        db.executescript('create table topics(id integer primary key,name text);'
                        'create table messages(topic_id integer,timestamp integer);')
        topics = sorted({row[0] for row in result['rows']})
        for index, topic in enumerate(topics):
            db.execute('insert into topics values(?,?)', (index, topic))
            for name, stamp, _ in result['rows']:
                if name != topic or (damage == 'missing_topic' and index == 0):
                    continue
                if damage == 'gap' and 6_000_000_000 < stamp < 8_000_000_000:
                    continue
                db.execute('insert into messages values(?,?)', (index, stamp))
    audit = recorded_history(tmp_path, 16_000_000_000)
    assert audit['complete'] is (damage == 'healthy')
    if damage == 'old_capacity':
        assert all(row['span_sim_s'] < 10 for row in audit['topics'].values())
    if os.environ.get('ELFIN_SNAPSHOT_CACHE_EVIDENCE'):
        destination = Path(os.environ['ELFIN_SNAPSHOT_CACHE_EVIDENCE'])
        destination.mkdir(parents=True, exist_ok=True)
        (destination/(damage+'.json')).write_text(json.dumps(dict(
            compiler=compiler, binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
            recorder_command=command, native_command=native.args, native=result,
            readiness=audit, scope='native retention and timestamp consumer only'), indent=2)+'\n')


@pytest.mark.parametrize('remaining,accept', [(8, True), (7, False)])
def test_total_input_budget_checks_bytes_before_reading(tmp_path, remaining, accept):
    from lidar_evidence import Inputs, MAX_TOTAL_INPUT, EvidenceError
    source = tmp_path/'eight'
    source.write_bytes(b'12345678')
    inputs = Inputs(tmp_path)
    inputs.files['already_measured'] = dict(bytes=MAX_TOTAL_INPUT-remaining, sha256='measured')
    if accept:
        assert inputs.track(source) == source
    else:
        with pytest.raises(EvidenceError, match='TOTAL_INPUT_SIZE_LIMIT'):
            inputs.track(source)


def test_official_lidar_cli_refuses_oversized_file_without_reading_it(tmp_path):
    from test_lidar_evidence import fixture
    fixture(tmp_path/'run')
    bag = next((tmp_path/'run/sensor_window').glob('*.db3'))
    # Sparse: exercise the official size refusal without allocating/reading8GiB.
    with bag.open('r+b') as stream:
        stream.truncate(8*1024**3+1)
    process = subprocess.run(['/usr/bin/python3', str(Path(__file__).with_name('lidar_evidence.py')),
        '--run', str(tmp_path/'run'), '--output', str(tmp_path/'audit.json')],
        capture_output=True, text=True, timeout=10)
    report = json.loads((tmp_path/'audit.json').read_text())
    assert process.returncode == 1 and report['verdict'] == 'FAIL'
    assert any(reason.startswith('INPUT_SIZE_LIMIT:') for reason in report['reasons'])
