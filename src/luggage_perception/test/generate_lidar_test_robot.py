"""Expand the current source URDF and bind mesh URIs to source assets."""
from pathlib import Path
import sys
import xacro
import xacro.substitution_args

source_root = Path(sys.argv[1]).resolve()
original_find = xacro.substitution_args._eval_find


def find_source(package):
    candidate = source_root / package
    return str(candidate) if candidate.is_dir() else original_find(package)


xacro.substitution_args._eval_find = find_source
robot = xacro.process_file(str(source_root / 'luggage_description/urdf/elfin_s20_with_camera.urdf.xacro'))
for mesh in robot.getElementsByTagName('mesh'):
    uri = mesh.getAttribute('filename')
    if uri.startswith('package://'):
        package, relative = uri[len('package://'):].split('/', 1)
        mesh.setAttribute('filename', (Path(find_source(package)) / relative).as_uri())
Path(sys.argv[2]).write_text(robot.toxml())
