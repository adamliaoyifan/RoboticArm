"""Run installed scene fastpath controls with immutable P0-A geometry/witnesses."""
import gzip
import json
import subprocess
from pathlib import Path

from ament_index_python.packages import get_package_prefix

EVIDENCE = Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence')
SOURCE = EVIDENCE / 'planning_p0a_self_collision_repair/20261211/gen2/g2r/inputs03_seed0/self_collision'
WITNESSES = EVIDENCE / 'planning_cpp_joint_decision_mvp/20261211/attempt01/wp_m2/safety_controls/g1r/c1_collision_results.json'


def test_installed_scene_fastpath_controls(tmp_path):
    request = tmp_path / 'request.cdr'
    request.write_bytes(gzip.decompress((SOURCE / 'certificate_request.cdr.gz').read_bytes()))
    witnesses = tmp_path / 'witnesses.txt'
    units = json.loads(WITNESSES.read_text())['units']
    witnesses.write_text(''.join(' '.join(format(v, '.17g') for v in unit['source_witness']['q']) + '\n' for unit in units))
    executable = Path(get_package_prefix('luggage_decision_core')) / 'lib/luggage_decision_core/scene_fastpath_controls'
    command = [str(executable), str(SOURCE / 'model.urdf'), str(SOURCE / 'model.srdf'), str(request), str(witnesses)]
    result = subprocess.run(command, capture_output=True, text=True, timeout=120)
    (tmp_path / 'controls.stdout').write_text(result.stdout)
    (tmp_path / 'controls.stderr').write_text(result.stderr)
    assert result.returncode == 0, result.stdout + result.stderr
    report = json.loads(result.stdout.strip().splitlines()[-1])
    assert report['pass'] and report['tool_collision_witnesses'] >= 4
    assert report['local_bound_hits'] > 0
    assert report['local_exact_queries'] < 20
