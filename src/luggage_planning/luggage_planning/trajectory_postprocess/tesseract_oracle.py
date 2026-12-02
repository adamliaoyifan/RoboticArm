"""Proposal constraints against the retained Tesseract snapshot.

No validity is exported to execution. The original MoveIt checker independently
checks the final controller interpolation with its original geometry/semantics.
"""
import time
import numpy as np
from scipy.spatial.transform import Rotation
from .scene_bridge import pose_matrix


class StateOracle:
    def __init__(self, environment, joint_names, *, deadline, clock=time.monotonic, derivative_mode="finite_difference"):
        from tesseract_robotics.tesseract_collision import ContactRequest, ContactTestType_ALL
        from tesseract_robotics.tesseract_common import CollisionMarginData
        if derivative_mode not in ("finite_difference", "contact_jacobian"):
            raise ValueError("POSTPROCESS_UNKNOWN_DERIVATIVE_MODE")
        self.derivative_mode = derivative_mode
        self.environment = environment
        self.group = environment.getJointGroup('elfin_arm')
        self.names = list(joint_names)
        if list(self.group.getJointNames()) != self.names:
            raise ValueError('POSTPROCESS_JOINT_ORDER_MISMATCH')
        self.manager = environment.getDiscreteContactManager()
        if self.manager is None:
            raise ValueError('POSTPROCESS_COLLISION_MANAGER_MISSING')
        if derivative_mode == 'contact_jacobian' and not self.manager.getName().startswith('Bullet'):
            raise ValueError('POSTPROCESS_CONTACT_JACOBIAN_BACKEND_UNQUALIFIED')
        self.manager.setActiveCollisionObjects(self.group.getActiveLinkNames())
        self.influence = .01  # Optimization influence only; not an admission margin.
        self.manager.setCollisionMarginData(CollisionMarginData(self.influence))
        self.request = ContactRequest(ContactTestType_ALL)
        self.deadline, self.clock = deadline, clock
        self.calls = 0

    def margins(self, joints, constraints):
        from tesseract_robotics.tesseract_collision import ContactResultMap, ContactResultVector
        if self.clock() >= self.deadline:
            raise TimeoutError('POSTPROCESS_STATE_CHECK_DEADLINE')
        if constraints.visibility_constraints:
            raise ValueError('POSTPROCESS_UNSUPPORTED_VISIBILITY_CONSTRAINT')
        self.calls += 1
        state = self.environment.getState(self.names, np.asarray(joints, dtype=float))
        self.manager.setCollisionObjectsTransform(state.link_transforms)
        contacts = ContactResultMap()
        self.manager.contactTest(contacts, self.request)
        vector = ContactResultVector()
        contacts.flattenCopyResults(vector)
        collision = min((contact.distance for contact in vector), default=self.influence)
        result = np.r_[collision, self.kinematic_margins(joints, constraints, state)]
        if not np.all(np.isfinite(result)):
            raise ValueError("POSTPROCESS_NONFINITE_CONSTRAINT_MARGIN")
        return result

    def kinematic_margins(self, joints, constraints, state):
        margins = []
        def matrix(frame):
            if frame == 'world':
                return np.eye(4)
            if frame not in state.link_transforms:
                raise ValueError('POSTPROCESS_CONSTRAINT_FRAME_UNAVAILABLE:'+frame)
            return np.asarray(state.link_transforms[frame].matrix())
        for constraint in constraints.joint_constraints:
            if constraint.joint_name not in self.names:
                raise ValueError('POSTPROCESS_CONSTRAINT_JOINT_UNAVAILABLE')
            value = joints[self.names.index(constraint.joint_name)]
            margins.extend([value-(constraint.position-constraint.tolerance_below),
                            constraint.position+constraint.tolerance_above-value])
        for constraint in constraints.position_constraints:
            region = constraint.constraint_region
            if region.meshes or len(region.primitives) != 1 or len(region.primitive_poses) != 1:
                raise ValueError('POSTPROCESS_ONLY_SINGLE_BOX_POSITION_REGION_SUPPORTED')
            shape = region.primitives[0]
            if shape.type != shape.BOX or len(shape.dimensions) != 3:
                raise ValueError('POSTPROCESS_ONLY_BOX_POSITION_REGION_SUPPORTED')
            target = constraint.target_point_offset
            point_world = matrix(constraint.link_name) @ np.array([target.x, target.y, target.z, 1.])
            world_from_region = matrix(constraint.header.frame_id) @ pose_matrix(region.primitive_poses[0])
            local = np.linalg.solve(world_from_region, point_world)[:3]
            margins.extend(np.asarray(shape.dimensions)/2.-np.abs(local))
        for constraint in constraints.orientation_constraints:
            q = constraint.orientation
            desired = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            actual = matrix(constraint.header.frame_id)[:3, :3].T @ matrix(constraint.link_name)[:3, :3]
            difference = Rotation.from_matrix(desired.T @ actual)
            if constraint.parameterization == 0:
                error = difference.as_euler('XYZ')
            elif constraint.parameterization == 1:
                error = difference.as_rotvec()
            else:
                raise ValueError('POSTPROCESS_UNSUPPORTED_ORIENTATION_PARAMETERIZATION')
            margins.extend(np.array([constraint.absolute_x_axis_tolerance,
                constraint.absolute_y_axis_tolerance, constraint.absolute_z_axis_tolerance])-np.abs(error))
        result = np.asarray(margins, dtype=float)
        if not np.all(np.isfinite(result)):
            raise ValueError('POSTPROCESS_NONFINITE_CONSTRAINT_MARGIN')
        return result

    def contact_value_and_jacobian(self, joints):
        """Closest-contact distance subgradient in world coordinates.

        This is proposal optimization, not a collision certificate. At contact
        feature switches the distance need not be differentiable. Retain all
        SWIG owners while reading their maps and contact vectors.
        """
        from tesseract_robotics.tesseract_collision import ContactResultMap, ContactResultVector
        if self.clock() >= self.deadline:
            raise TimeoutError('POSTPROCESS_STATE_CHECK_DEADLINE')
        self.calls += 1
        state = self.environment.getState(self.names, joints)
        self.manager.setCollisionObjectsTransform(state.link_transforms)
        contacts = ContactResultMap()
        self.manager.contactTest(contacts, self.request)
        vector = ContactResultVector()
        contacts.flattenCopyResults(vector)
        if not len(vector):
            return self.influence, np.zeros(6), state
        closest = min(vector, key=lambda contact: contact.distance)
        normal = np.asarray(closest.normal).reshape(3)
        base_rotation = np.asarray(state.link_transforms[self.group.getBaseLinkName()].matrix())[:3, :3]
        point_jacobians = []
        for index, link in enumerate(closest.link_names):
            jacobian = np.zeros((3, 6))
            if self.group.isActiveLinkName(link):
                point = np.asarray(closest.nearest_points_local[index]).reshape(3)
                jacobian = base_rotation @ np.asarray(self.group.calcJacobian(joints, link, point))[:3, :]
            point_jacobians.append(jacobian)
        gradient = normal @ (point_jacobians[1] - point_jacobians[0])
        if not np.all(np.isfinite(gradient)) or not np.isfinite(closest.distance):
            raise ValueError('POSTPROCESS_NONFINITE_CONTACT_GRADIENT')
        return float(closest.distance), gradient, state

    def differentiable(self, constraints):
        """Use either full finite differences or one contact Jacobian query."""
        from pydrake.autodiffutils import ExtractGradient, ExtractValue, InitializeAutoDiff
        def evaluate(joints):
            values = ExtractValue(joints).reshape(-1)
            autodiff = np.asarray(joints).dtype == object
            if not autodiff or self.derivative_mode == 'finite_difference':
                result = self.margins(values, constraints)
                if not autodiff:
                    return result
                jacobian = np.zeros((len(result), 6))
                for index in range(6):
                    shift = np.zeros(6)
                    shift[index] = 1e-6
                    jacobian[:, index] = (self.margins(values+shift, constraints)
                                         -self.margins(values-shift, constraints))/(2e-6)
            else:
                if constraints.visibility_constraints:
                    raise ValueError('POSTPROCESS_UNSUPPORTED_VISIBILITY_CONSTRAINT')
                collision, contact_gradient, state = self.contact_value_and_jacobian(values)
                residual = self.kinematic_margins(values, constraints, state)
                result = np.r_[collision, residual]
                jacobian = np.zeros((len(result), 6))
                jacobian[0] = contact_gradient
                # Path-region derivatives remain finite differences of exact FK,
                # without repeating collision queries at each perturbed state.
                if len(residual):
                    for index in range(6):
                        shift = np.zeros(6)
                        shift[index] = 1e-6
                        positive = self.environment.getState(self.names, values+shift)
                        negative = self.environment.getState(self.names, values-shift)
                        jacobian[1:, index] = (
                            self.kinematic_margins(values+shift, constraints, positive)
                            - self.kinematic_margins(values-shift, constraints, negative))/(2e-6)
            return InitializeAutoDiff(result, jacobian @ ExtractGradient(joints)).reshape(-1)
        return evaluate
