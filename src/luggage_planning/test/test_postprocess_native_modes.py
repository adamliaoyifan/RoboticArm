"""Installed compute-worker positive controls, skipped without explicit binary."""
import os,time
from pathlib import Path
import pytest
from rclpy.serialization import serialize_message,deserialize_message
from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
from moveit_msgs.msg import PlanningScene,Constraints
from test_postprocess_optimizer_adapters import simple_model
from luggage_planning.trajectory_postprocess.native_worker import FrozenPostprocessInput,NativePostprocessWorker


@pytest.mark.parametrize('derivative_mode',['finite_difference','contact_jacobian'])
@pytest.mark.parametrize('robot_mesh_policy',['exact','convex'])
@pytest.mark.parametrize('contact_manager',['bullet','fcl'])
@pytest.mark.parametrize('backend,count',[(b,n) for b in ('ompl_totg','drake','trajopt') for n in (2,3)])
def test_native_modes_preserve_endpoints_and_zero_event_derivatives(backend,count,tmp_path,contact_manager,robot_mesh_policy,derivative_mode):
    binary=os.environ.get('POSTPROCESS_TEST_WORKER')
    if not binary:pytest.skip('explicit installed native worker required')
    robot,semantic=simple_model()
    seed=JointTrajectory(joint_names=[f'elfin_joint{i}' for i in range(1,7)])
    for index in range(count):
        value=.2*index/(count-1)
        point=JointTrajectoryPoint(positions=[value]*6,velocities=[0.]*6,accelerations=[0.]*6)
        point.time_from_start.sec=index*10//(count-1);seed.points.append(point)
    frozen=FrozenPostprocessInput(robot,semantic,serialize_message(PlanningScene()),
        (serialize_message(Constraints()),),serialize_message(seed),(),.2,.2)
    records=[]
    worker=NativePostprocessWorker(binary,scratch_directory=tmp_path,
        recorder=lambda name,data:records.append(name),backend=backend,contact_manager=contact_manager,robot_mesh_policy=robot_mesh_policy,derivative_mode=derivative_mode)
    if backend == 'drake' and contact_manager == 'fcl' and derivative_mode == 'contact_jacobian':
        with pytest.raises(RuntimeError,match='CONTACT_JACOBIAN_BACKEND_UNQUALIFIED'):
            worker.generate(frozen,deadline=time.monotonic()+10.,cancelled=lambda:False)
        return
    data=worker.generate(frozen,deadline=time.monotonic()+10.,cancelled=lambda:False)
    output=deserialize_message(data,JointTrajectory)
    assert output.joint_names==seed.joint_names
    assert output.points[0].positions==seed.points[0].positions
    assert output.points[-1].positions==seed.points[-1].positions
    assert output.points[-1].time_from_start.sec<10
    for point in (output.points[0],output.points[-1]):
        assert list(point.velocities)==[0.]*6 and list(point.accelerations)==[0.]*6
    assert 'postprocess_output.cdr' in records
