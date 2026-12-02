"""Compute-only optional optimizer, followed by the native frozen-input checker.

The parent owns the wall deadline and kills this process on cancellation. exec
replaces this process with the native checker: there is no orphan solver child.
Nothing in this module creates an execution client or a certificate.
"""
import json
import os
from pathlib import Path
import sys
import time


def run(backend, native_executable, root, output, contact_manager="bullet", robot_mesh_policy="exact", derivative_mode="finite_difference", settings_json="{}"):
    from .optimizer_settings import OptimizerSettings
    settings = OptimizerSettings.deserialize(settings_json)
    started = time.monotonic()
    root = Path(root)
    def progress(stage, **details):
        with (root/'optimizer_progress.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(stage=stage,elapsed_s=time.monotonic()-started,
                backend=backend,contact_manager=contact_manager,robot_mesh_policy=robot_mesh_policy,derivative_mode=derivative_mode,settings=json.loads(settings.serialize()),**details))+'\n')
    progress('begin')
    fields = (root/'config.txt').read_text().split()
    budget, seed, step, vmax, amax = map(float, fields[:5])
    count = int(fields[5])
    anchors = tuple(map(int, fields[6:6+count]))
    deadline = started + budget
    # Imports, scene conversion and native postchecking all consume this window.
    from rclpy.serialization import deserialize_message, serialize_message
    from moveit_msgs.msg import PlanningScene, Constraints
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from .scene_bridge import tesseract_scene

    original = deserialize_message((root/'seed.cdr').read_bytes(), JointTrajectory)
    scene = deserialize_message((root/'scene.cdr').read_bytes(), PlanningScene)
    constraints = [deserialize_message((root/f'span_{i}.cdr').read_bytes(), Constraints)
                   for i in range(count+1)]
    generated = root/'optimized'
    generated.mkdir()
    progress('scene_begin')
    retained = tesseract_scene((root/'model.urdf').read_text(),
        (root/'model.srdf').read_text(), scene, generated, contact_manager=contact_manager, robot_mesh_policy=robot_mesh_policy,
        exact_robot_links=settings.exact_robot_links, decomposition_manifest=settings.decomposition_manifest, continuous=backend == "trajopt" and settings.trajopt_collision_mode == "cast_continuous")
    progress('scene_complete')
    environment = retained[0]
    rows = [list(p.positions) for p in original.points]
    result = JointTrajectory()
    result.joint_names = list(original.joint_names)
    progress('solve_begin')
    if backend == 'trajopt':
        from .trajopt_backend import optimize_rows
        positions = optimize_rows(environment, original.joint_names, rows, anchors,
                                  remaining_s=deadline-time.monotonic(), settings=settings, diagnostics=progress)
        for row in positions:
            point = JointTrajectoryPoint()
            point.positions = row.tolist()
            result.points.append(point)
        mode = 1  # Native TOTG, with original per-span constraints.
    elif backend == 'drake':
        from .drake_backend import optimize_spline
        duration = original.points[-1].time_from_start
        stamps, positions, velocities, accelerations, anchors = optimize_spline(
            environment, original.joint_names, rows, anchors, constraints,
            duration_s=duration.sec+duration.nanosec/1e9, velocity_limit=vmax,
            acceleration_limit=amax, deadline=deadline, derivative_mode=derivative_mode, diagnostics=progress, settings=settings)
        for stamp, row, velocity, acceleration in zip(stamps, positions, velocities, accelerations):
            point = JointTrajectoryPoint()
            point.positions, point.velocities, point.accelerations = (
                row.tolist(), velocity.tolist(), acceleration.tolist())
            point.time_from_start.sec, point.time_from_start.nanosec = divmod(int(stamp), 10**9)
            result.points.append(point)
        mode = 2  # Preserve B-spline derivatives; native interpolant checks.
    else:
        raise ValueError('UNKNOWN_POSTPROCESS_BACKEND')
    progress('solve_and_output_complete')
    (generated/'seed.cdr').write_bytes(serialize_message(result))
    for name in ('model.urdf', 'model.srdf', 'scene.cdr', *(f'span_{i}.cdr' for i in range(count+1))):
        os.symlink(root/name, generated/name)
    remaining = deadline-time.monotonic()
    if remaining <= 0:
        raise TimeoutError('OPTIMIZER_GENERATION_DEADLINE')
    config = [remaining, int(seed), step, vmax, amax, len(anchors), *anchors, mode]
    (generated/'config.txt').write_text(' '.join(map(str, config)))
    (root/'optimizer_summary.json').write_text(json.dumps(dict(
        backend=backend, certified=False, elapsed_s=time.monotonic()-started,
        input_knots=len(rows), output_knots=len(result.points), native_mode=mode)))
    sys.stdout.flush()
    sys.stderr.flush()
    progress('native_postcheck_begin')
    os.execv(native_executable, [native_executable, str(generated), str(output)])


if __name__ == '__main__':
    run(*sys.argv[1:])
