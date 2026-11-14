"""Compile and exercise the actual native geometric policy, without ROS effects."""
import os
from pathlib import Path
import subprocess

import pytest


@pytest.fixture(scope='module')
def departure_binary(tmp_path_factory):
    directory=tmp_path_factory.mktemp('pickup_departure_cpp')
    package=Path(__file__).resolve().parents[1]
    source=package/'test/pickup_departure_geometry_fixture.cpp'
    executable=directory/'policy'
    includes=[package/'include',Path('/usr/include/eigen3')]
    # Use the selected generated interfaces and their normal ROS dependencies.
    for prefix in os.environ['AMENT_PREFIX_PATH'].split(os.pathsep):
        root=Path(prefix)/'include'
        if root.is_dir():
            includes.append(root)
            includes.extend(p for p in root.iterdir() if p.is_dir())
    command=['c++','-std=c++17','-O0','-g0',str(source),'-o',str(executable)]
    command += [flag for root in includes for flag in ('-I',str(root))]
    built=subprocess.run(command,capture_output=True,text=True,timeout=60.)
    (directory/'compile.log').write_text(built.stdout+built.stderr)
    assert built.returncode==0,built.stderr[-5000:]
    return executable


@pytest.mark.parametrize('case',[
    'positive','normalized','missing','duplicate','frame','shape','dimensions',
    'nominal_penetration','footprint','downward','lateral_reference','finish_overlap',
    'rotation','attachment','nominal_dimensions','downward_sample','footprint_sample',
    'reentry','unordered_trials','not_finished','free_footprint','tilted_world','nonfinite_sample',
    'support_datum_below','support_datum_above','nominal_below_support','ordered_descent',
    'vertex_descent','envelope_vertex_descent','tilted_overlap',
])
def test_native_departure_geometry_contract(departure_binary,case):
    result=subprocess.run([str(departure_binary),case],capture_output=True,text=True,timeout=5.)
    assert result.returncode==0,result.stdout+result.stderr
