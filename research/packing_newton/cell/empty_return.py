"""Replay only the exact empty-tool samples admitted by the Humble route validator."""
import numpy as np


def execute_empty_return(controller, case, route):
    from packing_newton.arm.kinematics import S20
    from packing_newton.devices import feedback

    if (controller.stopped or controller.holding is not False or controller.last_joints is None
            or case['plan_digest'] not in controller.completed):
        raise ValueError('EMPTY_RETURN_NOT_READY')
    times = np.asarray(route['sample_times_ns'], dtype=float)
    states = np.asarray(route['sample_positions_flat'], dtype=float).reshape(-1, 6)
    target = np.asarray(route['pickup_joints_rad'], dtype=float)
    if (not 2 <= len(states) <= 50000 or times.shape != (len(states),) or target.shape != (6,)
            or not np.isfinite(times).all() or not np.isfinite(states).all() or not np.isfinite(target).all()
            or times[0] != 0 or np.any(np.diff(times) <= 0) or np.any(np.diff(times) > 1e7 + .01)
            or not np.allclose(controller.last_joints, states[0], atol=1e-5, rtol=0)
            or not np.allclose(target, states[-1], atol=1e-5, rtol=0)):
        raise ValueError('EMPTY_RETURN_SAMPLE_MISMATCH')
    model = S20(case['urdf_xml'])
    if np.any(states < model.limits[:, 0]) or np.any(states > model.limits[:, 1]):
        raise ValueError('EMPTY_RETURN_JOINT_LIMIT')
    constraints = case['controller']['constraints']
    tracking, goal = np.asarray([[constraints[j][key] for j in model.joint_names]
                                 for key in ('trajectory', 'goal')], dtype=float)
    start = controller.clock_s
    report = dict(world=controller.world, plan_digest=case['plan_digest'], holding=False,
                  route_digest=route['route_digest'], certificate_sha256=route['certificate_sha256'],
                  feedback=[], events=[], ok=False, stopped=True, reason='return_tracking_limit')
    for t, state in zip(times, states):
        model.fk(state)
        measured = feedback(model, state)
        errors = np.abs(state - measured)
        controller.clock_s = start + t * 1e-9
        controller.last_joints = measured
        report['feedback'].append(dict(t_s=controller.clock_s, phase='return', holding=False,
            target_rad=state.tolist(), measured_rad=measured.tolist(), error_rad=errors.tolist()))
        if np.any((tracking > 0) & (errors > tracking)):
            controller.stopped = True
            return report
    if np.any((goal > 0) & (errors > goal)) or not np.allclose(measured, target, atol=1e-5, rtol=0):
        controller.stopped = True
        return report
    report.update(ok=True, stopped=False, reason='complete')
    return report
