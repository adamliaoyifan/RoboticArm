"""Session-local IK initial guesses from fully CAD-validated path segments.

No collision decision or trajectory is cached here. Every resulting segment
still runs the normal joint-limit, CAD, attachment and line/flip checks.
"""
import re
import numpy as np


class VerifiedIKSeeds:
    def __init__(self, capacity=1024, enabled=True):
        self.capacity = capacity
        self.enabled = enabled
        self.entries = {}
        self.stats = dict(lookups=0,nearby_seeds=0,exact_reuses=0,
                          warm_solves=0,warm_iterations=0,full_solves=0)

    @staticmethod
    def stage(stage):
        return re.sub(r'^B\d+_', '', stage)

    def remember(self, stage, records):
        if not self.enabled:return
        for position,rotation,q in records:
            quaternion = np.asarray(rotation,dtype=float).copy()
            if quaternion[-1]<0:quaternion *= -1
            key = (self.stage(stage),*np.round(np.r_[position,quaternion],7))
            self.entries[key] = (np.array(position,copy=True),quaternion,np.array(q,copy=True))
        while len(self.entries)>self.capacity:
            self.entries.pop(next(iter(self.entries)))

    def lookup(self, stage, position, rotation, reference_q):
        self.stats['lookups'] += 1
        best = None
        for key,(p,quat,q) in self.entries.items():
            if key[0] != self.stage(stage):continue
            distance = float(np.linalg.norm(p-position))
            dot = min(1.,abs(float(quat@rotation)))
            angle = 2*np.arccos(dot)
            # Stay near both the pose and the current joint branch.
            if distance>.03 or angle>.12 or np.max(abs(q-reference_q))>.35:
                continue
            score = distance+.1*angle
            if best is None or score<best[0]:
                best = (score,p,quat,q)
        if best is None:return None
        self.stats['nearby_seeds'] += 1
        _,p,quat,q = best
        exact = np.linalg.norm(p-position)<1e-7 and abs(float(quat@rotation))>1-1e-12
        return q.copy(),exact

    @staticmethod
    def accept(ik, q, position, rotation):
        import newton
        from newton_ik_planner import IK_ROTATION_TOLERANCE
        ik.model.joint_q.assign(np.asarray(q,dtype=np.float32))
        newton.eval_fk(ik.model,ik.model.joint_q,ik.model.joint_qd,ik.model)
        actual = ik.model.body_q.numpy()[ik.contact_body]
        error = float(np.linalg.norm(actual[:3]-position))
        angle = ik._quat_error(actual[3:7],rotation)
        limits = bool(np.all(q>=ik.model.joint_limit_lower.numpy()[:6]-1e-4)
                      and np.all(q<=ik.model.joint_limit_upper.numpy()[:6]+1e-4))
        ik.last_diagnostics = dict(position_error_m=error,rotation_error_rad=angle,
                                   joint_limits=limits,collision_free=None,
                                   verified_seed_initialization=True)
        return limits and error<=min(.005,ik.position_tolerance_m) and angle<=IK_ROTATION_TOLERANCE

    @staticmethod
    def short_solve(ik,position,rotation,candidate):
        import warp as wp
        ik.position_objective.set_target_position(0,wp.vec3(*position))
        ik.rotation_objective.set_target_rotation(0,wp.vec4(*rotation))
        q = wp.array(np.asarray(candidate,dtype=np.float32).reshape(1,-1),
                     dtype=wp.float32,device=ik.model.joint_q.device)
        ik.solver.step(q,q,iterations=8)
        solution = q.numpy()[0].copy()
        return solution

    def solve(self, ik, position, rotation, reference_q, stage):
        found = self.lookup(stage,np.asarray(position),np.asarray(rotation),reference_q) if self.enabled else None
        if found is not None:
            candidate,exact = found
            if exact and self.accept(ik,candidate,position,rotation):
                self.stats['exact_reuses'] += 1
                return True,candidate
            # A short warm solve is accepted only after the same FK/limit tests.
            # Failure falls back to the original 35-iteration solve and seed.
            solution = self.short_solve(ik,position,rotation,candidate)
            self.stats['warm_iterations'] += 8
            if self.accept(ik,solution,position,rotation):
                self.stats['warm_solves'] += 1
                return True,solution
        self.stats['full_solves'] += 1
        return ik._solve_once(position,rotation,reference_q,check_collision=False)
