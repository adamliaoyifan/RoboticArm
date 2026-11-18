"""Three distinct RPC controls, once each; no ROS/Gazebo or product retries."""
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import time
import uuid

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[6]


def save(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    # Freeze the input matrix before executing any transport request.
    plan = dict(
        scope='Installed ign CLI with controlled ign-transport peer; NOT Gazebo causality or reliability',
        created_at=datetime.now().astimezone().isoformat(),
        head=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
        fixture_sha256=sha(OUT / 'service_fixture.cc'), runner_sha256=sha(Path(__file__)),
        cases=[dict(name='absent', server=False, delay_ms=0),
               dict(name='healthy', server=True, delay_ms=0),
               dict(name='late_reply', server=True, delay_ms=3000)],
        repetitions_per_case=1, product_cases=0, cli_request_timeout_ms=2000,
        subprocess_timeout_s=3, server_lease_s=12, campaign_wall_s=60,
        maximum_artifact_bytes=1024*1024,
        assertions=['healthy returns zero and stdout data true with fixture effect observed',
                    'absent has no peer/effect, zero exit and empty stdout',
                    'late_reply has observed request/effect, zero exit and empty stdout',
                    'all owned peers exit and are reaped'],
        aggregation='AND over three distinct boundary controls; not a per-unit success-rate gate')
    save(OUT / 'plan.json', plan)
    campaign_start = time.monotonic()
    flags = shlex.split(subprocess.check_output(
        ['pkg-config', '--cflags', '--libs', 'ignition-transport11', 'ignition-msgs8'], text=True))
    with tempfile.TemporaryDirectory(prefix='elfin-rpc-control-') as temp:
        binary = Path(temp) / 'peer'
        command = ['g++', '-std=c++17', str(OUT / 'service_fixture.cc'), '-o', str(binary), *flags]
        compiled = subprocess.run(command, capture_output=True, text=True, timeout=30)
        save(OUT / 'compile.json', dict(command=command, returncode=compiled.returncode,
             stdout=compiled.stdout, stderr=compiled.stderr,
             compiler=subprocess.check_output(['g++', '--version'], text=True).splitlines()[0],
             libraries=subprocess.check_output(['pkg-config', '--modversion',
                 'ignition-transport11', 'ignition-msgs8'], text=True)))
        compiled.check_returncode()
        binary_sha256 = sha(binary)
        results = []
        for case in plan['cases']:
            if time.monotonic() - campaign_start >= plan['campaign_wall_s']:
                raise TimeoutError('control campaign wall budget')
            folder = OUT / case['name']
            folder.mkdir(exist_ok=False)
            env = dict(os.environ, IGN_PARTITION='attachment-control-' + uuid.uuid4().hex)
            events, ready = folder / 'events.jsonl', folder / 'ready.txt'
            peer = None
            peer_log = (folder / 'peer.log').open('w')
            peer_command = None
            try:
                if case['server']:
                    peer_command = [str(binary), str(events), str(case['delay_ms']), str(ready)]
                    peer = subprocess.Popen(peer_command, env=env, stdout=peer_log, stderr=subprocess.STDOUT)
                    deadline = time.monotonic() + 3
                    while not ready.exists():
                        if peer.poll() is not None or time.monotonic() >= deadline:
                            raise RuntimeError('fixture failed to advertise')
                        time.sleep(.01)
                request = ('entity {id: 1} plugins {name: "ignition::gazebo::systems::DetachableJoint" '
                           'filename: "ignition-gazebo-detachable-joint-system" '
                           'innerxml: "<parent_link>fixture_parent</parent_link>"}')
                command = ['ign', 'service', '-s', '/world/attachment_rpc_control/entity/system/add',
                           '--reqtype', 'ignition.msgs.EntityPlugin_V', '--reptype', 'ignition.msgs.Boolean',
                           '--timeout', '2000', '--req', request]
                start = time.monotonic_ns()
                client = subprocess.run(command, capture_output=True, text=True, timeout=3, env=env)
                stop = time.monotonic_ns()
                (folder / 'client.stdout').write_text(client.stdout)
                (folder / 'client.stderr').write_text(client.stderr)
                if peer is not None:
                    peer.wait(timeout=8)
                observed = [json.loads(s) for s in events.read_text().splitlines()] if events.exists() else []
                effect = any(row['stage'] == 'fixture_effect_committed' for row in observed)
                output_ok = ('data: true' in client.stdout) if case['name'] == 'healthy' else client.stdout == ''
                result = dict(case=case['name'], partition=env['IGN_PARTITION'], command=command,
                    peer_command=peer_command, peer_binary_sha256=binary_sha256,
                    begin_ns=start, end_ns=stop, elapsed_s=(stop-start)/1e9,
                    returncode=client.returncode, stdout=client.stdout, stderr=client.stderr,
                    events=observed, fixture_effect_observed=effect,
                    peer_exit_code=peer.returncode if peer else None,
                    pass_control=client.returncode == 0 and output_ok and effect == case['server']
                        and (peer is None or peer.returncode == 0))
                save(folder / 'result.json', result)
                results.append(result)
            finally:
                if peer is not None and peer.poll() is None:
                    peer.terminate()
                    try:
                        peer.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        peer.kill()
                        peer.wait()
                peer_log.close()
        equivalent = all(results[0][field] == results[2][field] for field in ['returncode', 'stdout', 'stderr'])
        summary = dict(scope=plan['scope'], cases=results,
                       absent_and_late_cli_observations_identical=equivalent,
                       elapsed_s=time.monotonic()-campaign_start,
                       all_controls_passed=all(row['pass_control'] for row in results),
                       live_historical_cause='not_evaluated')
        save(OUT / 'summary.json', summary)
        print(json.dumps({key: value for key, value in summary.items() if key != 'cases'}))
        return 0 if summary['all_controls_passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
