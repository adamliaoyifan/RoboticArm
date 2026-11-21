# Bounded archived-camera IK visibility comparison

Before execution: compare the single archived camera target across a fixed set
of eight deterministic offline IK seeds. Inputs are the archived robot URDF,
GetPositionIK request/response and commanded joint target, the already-frozen
453 unknown voxel centres, and identity-checked robot collision meshes. No
container mesh, simulator entity, future box sequence or assumed free space is
an input. The target pose is unchanged; this isolates physical IK branches from
camera intent and winding representation.

Seeds: original IK response; archived request seed; limits midpoint; original
solution with joint 2 reflected; joint 3 reflected; joints 2/3 reflected;
joint 5 reflected; joints 3/5 reflected. Clamp seeds to actual URDF bounds before
the existing deterministic `refine_to_pose` call; a seed is not a command.
Each of eight cells runs once, at most 200 least-squares evaluations as already
implemented by the solver. Limit 120 s wall time, one process, 2 GiB target RSS.
There are zero ROS services/actions, native integrations, admission calls,
simulator processes or physical motions. All failures and exact seeds remain.

Qualification: forward-kinematics pose residuals and actual joint limits are
reported for every converged solution. Compare camera-centre line segments with
only the robot's own collision meshes using the qualified finite-segment
intersection adapter. Report the number of occluded unknown centres for each
solution and distinguish actual physical branches from q+2pi equivalents.
This is a controlled visibility mechanism experiment, not a route/whole-arm
collision certification, measured map improvement or permission to ship a new
runtime branch. No unconverged or unchecked solution may be used as a motion
target. A visibility improvement leaves foreground environmental occlusion and
actual observation/re-certification obligations intact.
