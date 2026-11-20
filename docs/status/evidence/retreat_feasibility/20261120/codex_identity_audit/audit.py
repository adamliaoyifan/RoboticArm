"""Read-only model identity audit; run with scripts/production/run.sh python3."""
import gzip
import hashlib
import json
from pathlib import Path

import yaml
from luggage_msgs.srv import CheckGraspLocalPaths
from rclpy.serialization import deserialize_message

ROOT = Path(__file__).resolve().parents[6]
ARCHIVE = ROOT / 'docs/status/evidence/packing_native_coverage_repair/20261119/evaluation/claude_eval/original3/runtime'
REPLAY = ROOT / 'docs/status/evidence/retreat_feasibility/20261120/claude_collect_g3'


def audit():
    urdf = (ARCHIVE / 'robot.urdf').read_bytes()
    srdf = (ARCHIVE / 'robot.srdf').read_bytes()
    manifest = json.loads((ARCHIVE / 'launch.json').read_text())
    request = deserialize_message(gzip.decompress(
        (ARCHIVE / 'prepare/00037.cdr.gz').read_bytes()), CheckGraspLocalPaths.Request)
    response = deserialize_message(gzip.decompress(
        (REPLAY / 't5_P0_local_verbatim_response.cdr.gz').read_bytes()), CheckGraspLocalPaths.Response)
    replay_request = deserialize_message(gzip.decompress(
        (REPLAY / 't5_P0_local_verbatim_request.cdr.gz').read_bytes()), CheckGraspLocalPaths.Request)
    params = yaml.safe_load((REPLAY / 't5_local_params.yaml').read_text())['/**']['ros__parameters']
    identities = {
        'archive_utf8_urdf_plus_srdf': hashlib.sha256(urdf + srdf).hexdigest(),
        'launch_manifest': manifest['model_sha256'],
        'historical_local_request': request.model_sha256,
        'g3_local_replay_request': replay_request.model_sha256,
        'g3_native_local_response': response.model_sha256,
        'g3_replay_yaml_strings': hashlib.sha256((params['robot_description'] +
            params['robot_description_semantic']).encode('utf-8')).hexdigest(),
    }
    exact = params['robot_description'].encode('utf-8') == urdf and params[
        'robot_description_semantic'].encode('utf-8') == srdf
    assert exact and len(set(identities.values())) == 1
    # Reproduce only the shell transport transformation; no service is launched.
    shell_urdf = urdf.rstrip(b'\n') + b'\n'
    shell_srdf = srdf.rstrip(b'\n') + b'\n'
    return {
        'outcome': 'pass',
        'identities': identities,
        'archive_bytes': {'urdf': len(urdf), 'srdf': len(srdf)},
        'replay_yaml_preserves_exact_archive_bytes': exact,
        'shell_script_reconstructed_input_sha256': hashlib.sha256(shell_urdf + shell_srdf).hexdigest(),
        'conclusion': 'Original bytes exist and native g3 P0 response matches them. Missing model identity is not a supported P1 blocker.',
        'limits': 'Read-only historical audit. Does not execute P1 or establish why its harness was not run. Shell transform is demonstrated; no surviving mismatched native response was identified.',
    }


if __name__ == '__main__':
    print(json.dumps(audit(), indent=2))
