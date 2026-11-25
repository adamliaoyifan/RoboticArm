"""Hash the preserved local evidence once; never rewrites prior case files."""
import datetime
import hashlib
import json
from pathlib import Path
import psutil
root = Path(__file__).resolve().parent
output = root/'manifest.sha256'
assert not output.exists()
residuals = []
for process in psutil.process_iter(['pid', 'name', 'cmdline']):
    try:
        name = process.info['name'] or ''
        command = process.info['cmdline'] or []
        if name in ['move_group', 'robot_state_publisher', 'gzserver', 'gzclient', 'parameter_bridge'] or (
                len(command) >= 3 and 'ros2' in Path(command[0]).name and 'launch' in command and 'luggage_gazebo' in command):
            residuals.append(process.info)
    except (psutil.NoSuchProcess, psutil.AccessDenied):
        pass
assert not residuals, residuals
(root/'final_environment.json').write_text(json.dumps(dict(time=datetime.datetime.now().astimezone().isoformat(),
    residuals=residuals, independent_release_created=False), indent=2)+'\n')
paths = sorted(path for path in root.rglob('*') if path.is_file() and path != output and
    '__pycache__' not in path.parts and path.name not in ['seal.stdout.log','seal.stderr.log'])
size = 0
with output.open('x') as stream:
    for path in paths:
        digest = hashlib.sha256()
        with path.open('rb') as source:
            for block in iter(lambda: source.read(4*1024*1024), b''):
                digest.update(block)
                size += len(block)
        stream.write(digest.hexdigest()+'  '+str(path.relative_to(root))+'\n')
print(json.dumps(dict(files=len(paths), bytes=size, manifest_sha256=hashlib.sha256(output.read_bytes()).hexdigest())))
