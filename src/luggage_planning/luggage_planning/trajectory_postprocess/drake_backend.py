"""Warm-started Drake B-spline proposal with frozen-scene constraints.

The collision oracle retains triangle meshes, including a concave ULD, rather
than asking Drake to convexify them. Its gradients are finite differences.
The outer subprocess enforces the generation deadline; native final checking
remains authoritative for the actual controller interpolant.
"""
from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
import math
import time
import numpy as np


def optimize_spline(environment, joint_names, rows, anchor_indices, constraints,
                    *, duration_s, velocity_limit, acceleration_limit, deadline, derivative_mode="finite_difference", diagnostics=None, settings=None):
    from scipy.interpolate import make_interp_spline
    from pydrake.math import BsplineBasis
    from pydrake.trajectories import BsplineTrajectory
    from pydrake.planning import KinematicTrajectoryOptimization
    from pydrake.solvers import PyFunctionConstraint, SnoptSolver, IpoptSolver, SolverOptions
    from .tesseract_oracle import StateOracle

    from .optimizer_settings import OptimizerSettings
    settings = settings or OptimizerSettings()
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 6 or len(rows) < 2 or not np.all(np.isfinite(rows)):
        raise ValueError('DRAKE_SIX_FINITE_RAW_JOINTS_REQUIRED')
    if not math.isfinite(duration_s) or duration_s <= 0:
        raise ValueError('DRAKE_POSITIVE_INITIAL_DURATION_REQUIRED')
    anchors = [0, *anchor_indices, len(rows)-1]
    if len(constraints) != len(anchors)-1 or anchors != sorted(set(anchors)):
        raise ValueError('DRAKE_EXACT_SPAN_CONSTRAINTS_REQUIRED')
    oracle = StateOracle(environment, joint_names, deadline=deadline, derivative_mode=derivative_mode)
    limits = np.asarray(oracle.group.getLimits().joint_limits)
    # Extra midpoints provide free control variables between required witnesses.
    parameters = np.linspace(0., 1., len(rows))
    initial_parameters = np.linspace(0., 1., max(settings.drake_minimum_samples, 2*len(rows)-1))
    interpolated = np.column_stack([np.interp(initial_parameters, parameters, rows[:, j])
                                   for j in range(6)])
    zero = np.zeros(6)
    interpolant = make_interp_spline(initial_parameters*duration_s, interpolated, k=5,
        bc_type=([(1, zero), (2, zero)], [(1, zero), (2, zero)]))
    initial = BsplineTrajectory(BsplineBasis(6, interpolant.t.tolist()),
                               [q.reshape(6, 1) for q in interpolant.c])
    problem = KinematicTrajectoryOptimization(initial)
    problem.AddDurationConstraint(max(.001, duration_s*.001), duration_s)
    problem.AddDurationCost(1.)
    problem.AddPathEnergyCost(.001)
    problem.AddPositionBounds(limits[:, 0], limits[:, 1])
    problem.AddVelocityBounds(np.full(6, -velocity_limit), np.full(6, velocity_limit))
    problem.AddAccelerationBounds(np.full(6, -acceleration_limit), np.full(6, acceleration_limit))
    for endpoint in (0., 1.):
        problem.AddPathVelocityConstraint(zero, zero, endpoint)
        problem.AddPathAccelerationConstraint(zero, zero, endpoint)
    for index in anchors:
        problem.AddPathPositionConstraint(rows[index], rows[index], parameters[index])
    # Finite collocation guides optimization; it is not continuous certification.
    evaluators = []
    added = set()
    def add_sample(span, parameter):
        key=(span,float(parameter))
        if key not in added:
            problem.AddPathPositionConstraint(evaluators[span],float(parameter))
            added.add(key)
    for span,(first,last,constraint) in enumerate(zip(anchors, anchors[1:], constraints)):
        margin_count = len(oracle.margins(rows[first], constraint))
        lower = np.zeros(margin_count)
        lower[0] = settings.drake_collision_clearance - PENETRATION_TOLERANCE_M
        evaluator = PyFunctionConstraint(6, oracle.differentiable(constraint),
            lower, np.full(margin_count, np.inf), 'FrozenSceneAndPathConstraints')
        evaluators.append(evaluator)
        for parameter in np.linspace(parameters[first], parameters[last], min(9, 2*(last-first)+1)):
            add_sample(span,parameter)
    solver = SnoptSolver() if settings.drake_solver == "snopt" else IpoptSolver()
    if not solver.available() or not solver.enabled():
        raise ValueError('DRAKE_SOLVER_UNAVAILABLE:'+settings.drake_solver)
    options = SolverOptions()
    if settings.drake_solver == 'snopt':
        options.SetOption(solver.solver_id(), 'Major iterations limit', settings.drake_major_iterations)
        if settings.drake_total_iterations:
            options.SetOption(solver.solver_id(), 'Iterations limit', settings.drake_total_iterations)
    else:
        options.SetOption(solver.solver_id(), 'max_iter', settings.drake_major_iterations)
        options.SetOption(solver.solver_id(), 'tol', 1e-6)
        options.SetOption(solver.solver_id(), 'hessian_approximation', 'limited-memory')
        options.SetOption(solver.solver_id(), 'print_level', 0)
    for refinement in range(settings.drake_refinement_rounds+1):
        result = solver.Solve(problem.prog(), None, options)
        if time.monotonic() >= deadline:
            raise TimeoutError('DRAKE_GENERATION_DEADLINE')
        if diagnostics is not None:
            details = result.get_solver_details()
            infeasible = result.GetInfeasibleConstraintNames(problem.prog(), 1e-6)
            diagnostics('drake_solver_return', refinement=refinement,success=result.is_success(),
                result=str(result.get_solution_result()), info=int(getattr(details,'info',-1)),
                infeasible_count=len(infeasible), infeasible_examples=infeasible[:8])
        if not result.is_success():
            raise ValueError('DRAKE_NO_VALID_SOLUTION:'+str(result.get_solution_result()))
        trajectory = problem.ReconstructTrajectory(result)
        if settings.drake_refinement_rounds == 0:
            break
        violations=[]
        for span,(first,last,constraint) in enumerate(zip(anchors,anchors[1:],constraints)):
            # This is a bounded proposal check, not the native 10ms certificate.
            samples=np.linspace(parameters[first],parameters[last],min(257,max(17,8*(last-first)+1)))
            bad=[]
            for parameter in samples:
                q=trajectory.value(float(parameter)*trajectory.end_time()).reshape(6)
                margins=oracle.margins(q,constraint)
                margins[0]-=settings.drake_collision_clearance - PENETRATION_TOLERANCE_M
                worst=float(np.min(margins))
                if worst < -1e-6:
                    bad.append((worst,span,float(parameter)))
            # Bound added work per span and retain distributed candidates next round.
            violations.extend(sorted(bad)[:4])
        if diagnostics is not None:
            diagnostics('drake_refinement_check',refinement=refinement,violations=violations)
        if not violations:
            break
        if refinement == settings.drake_refinement_rounds:
            raise ValueError('DRAKE_REFINEMENT_EXHAUSTED')
        before=len(added)
        for _,span,parameter in violations:
            add_sample(span,parameter)
        if len(added)==before:
            raise ValueError('DRAKE_REFINEMENT_NO_NEW_CONSTRAINT')
        # Warm-start the same optimization problem; no deadline or quota reset.
        problem.prog().SetInitialGuessForAllVariables(result.GetSolution(problem.prog().decision_variables()))
    duration = trajectory.end_time()
    count = math.ceil(duration/.01)+1
    if count+len(anchors) > 50000:
        raise ValueError('DRAKE_OUTPUT_SAMPLE_CAP')
    anchor_ns = np.rint(parameters[anchors]*duration*1e9).astype(np.int64)
    times_ns = np.unique(np.r_[np.rint(np.linspace(0., duration, count)*1e9).astype(np.int64), anchor_ns])
    positions = np.array([trajectory.value(t/1e9).reshape(6) for t in times_ns])
    velocities = np.array([trajectory.EvalDerivative(t/1e9, 1).reshape(6) for t in times_ns])
    accelerations = np.array([trajectory.EvalDerivative(t/1e9, 2).reshape(6) for t in times_ns])
    output_anchors = []
    for original, stamp in zip(anchors, anchor_ns):
        index = int(np.searchsorted(times_ns, stamp))
        if np.max(np.abs(positions[index]-rows[original])) > 1e-6:
            raise ValueError('DRAKE_ANCHOR_CHANGED')
        positions[index] = rows[original]
        output_anchors.append(index)
    velocities[[0, -1]] = 0.
    accelerations[[0, -1]] = 0.
    return times_ns, positions, velocities, accelerations, tuple(output_anchors[1:-1])
