from dataclasses import dataclass, field

import numpy as np

from jackal_gen3lite_teleop import whole_body_core as core

ARM_FRAME = 'arm_0_base_link'
END_EFFECTOR = 'arm_0_end_effector_link'

BASE_OBSTACLE_MARGIN = 0.10
ARM_OBSTACLE_MARGIN = 0.08
ARM_FLOOR_MARGIN = 0.05
ARM_BODY_MARGIN = 0.05
PREDICTION_HORIZON = 0.20
MAX_JOINT_SPEED = 2.0
DAMPING = 0.05
ESCAPE_MARGIN = 0.001


@dataclass
class SafetyDecision:
    base_linear: float
    base_angular: float
    arm_linear: list
    arm_angular: list
    blocked: list = field(default_factory=list)
    reasons: list = field(default_factory=list)


class HandSafety:
    def __init__(self, robot, world=None,
                 base_obstacle_margin=BASE_OBSTACLE_MARGIN,
                 arm_obstacle_margin=ARM_OBSTACLE_MARGIN,
                 arm_floor_margin=ARM_FLOOR_MARGIN,
                 arm_body_margin=ARM_BODY_MARGIN,
                 horizon=PREDICTION_HORIZON):
        self.robot = robot
        self.world = core.World() if world is None else world
        self.base_obstacle_margin = float(base_obstacle_margin)
        self.arm_obstacle_margin = float(arm_obstacle_margin)
        self.arm_floor_margin = float(arm_floor_margin)
        self.arm_body_margin = float(arm_body_margin)
        self.horizon = float(horizon)

    def arm_velocity(self, q, linear, angular, frame=ARM_FRAME):
        twist = np.concatenate([np.asarray(linear, dtype=float),
                                np.asarray(angular, dtype=float)])
        if not np.any(twist):
            return np.zeros(6)
        frames, axes = self.robot.frames(q)
        transform = frames[frame][:3, :3]
        twist = np.concatenate([transform @ twist[:3], transform @ twist[3:]])
        end = frames[END_EFFECTOR][:3, 3]
        jacobian = np.zeros((6, 6))
        for index, (axis, origin) in enumerate(axes):
            jacobian[:3, index] = np.cross(axis, end - origin)
            jacobian[3:, index] = axis
        matrix = jacobian @ jacobian.T + DAMPING ** 2 * np.eye(6)
        velocity = jacobian.T @ np.linalg.solve(matrix, twist)
        largest = float(np.max(np.abs(velocity)))
        if largest > MAX_JOINT_SPEED:
            velocity *= MAX_JOINT_SPEED / largest
        return velocity

    def clearances(self, base, q):
        centers, radii, links = self.robot.arm_spheres(q)
        matrix = core.base_matrix(base)
        placed = centers @ matrix[:3, :3].T + matrix[:3, 3]
        arm, arm_name = self.world.sphere_clearance(placed, radii)
        chassis, chassis_name = self.world.base_clearance(base)
        floor = float((placed[:, 2] - radii).min())
        body = core.body_clearance(centers, radii, links)
        return {'base': chassis, 'base_name': chassis_name,
                'arm': arm, 'arm_name': arm_name,
                'floor': floor, 'body': body}

    def predict(self, base, q, base_linear, base_angular, arm_velocity):
        command = np.zeros(8)
        command[0] = base_linear
        command[1] = base_angular
        new_base = core.integrate(base, q, command, self.horizon)[0]
        new_q = np.clip(q + arm_velocity * self.horizon,
                        self.robot.lower, self.robot.upper)
        return self.clearances(new_base, new_q)

    def worsening(self, predicted, current, key, margin):
        return predicted[key] < margin and predicted[key] < current[key] + ESCAPE_MARGIN

    def problems(self, current, predicted):
        found = []
        if self.worsening(predicted, current, 'base', self.base_obstacle_margin):
            found.append(('base', 'base close to %s (%.3f m)' % (
                predicted['base_name'], predicted['base'])))
        if self.worsening(predicted, current, 'arm', self.arm_obstacle_margin):
            found.append(('arm', 'arm close to %s (%.3f m)' % (
                predicted['arm_name'], predicted['arm'])))
        if self.worsening(predicted, current, 'floor', self.arm_floor_margin):
            found.append(('arm', 'arm close to floor (%.3f m)' % predicted['floor']))
        if self.worsening(predicted, current, 'body', self.arm_body_margin):
            found.append(('arm', 'arm close to robot body (%.3f m)' % predicted['body']))
        return found

    def evaluate(self, base, q, base_linear, base_angular, arm_linear, arm_angular):
        current = self.clearances(base, q)
        arm_linear = list(arm_linear)
        arm_angular = list(arm_angular)
        active_arm = any(arm_linear) or any(arm_angular)
        arm_velocity = self.arm_velocity(q, arm_linear, arm_angular)
        zero = np.zeros(6)
        blocked = []
        reasons = []

        linear = base_linear if base_linear != 0.0 else 0.0
        if linear != 0.0:
            found = self.problems(current, self.predict(base, q, linear, 0.0, zero))
            if found:
                blocked.append('base_linear')
                reasons.extend(message for _, message in found)
                linear = 0.0

        angular = base_angular if base_angular != 0.0 else 0.0
        if angular != 0.0:
            found = self.problems(current, self.predict(base, q, 0.0, angular, zero))
            if found:
                blocked.append('base_angular')
                reasons.extend(message for _, message in found)
                angular = 0.0

        if active_arm:
            found = self.problems(current, self.predict(base, q, 0.0, 0.0, arm_velocity))
            if found:
                blocked.append('arm')
                reasons.extend(message for _, message in found)
                arm_linear = [0.0, 0.0, 0.0]
                arm_angular = [0.0, 0.0, 0.0]
                arm_velocity = zero
                active_arm = False

        combined = self.problems(
            current, self.predict(base, q, linear, angular, arm_velocity))
        if combined:
            if any(axis == 'base' for axis, _ in combined) and (linear != 0.0 or angular != 0.0):
                if linear != 0.0 and 'base_linear' not in blocked:
                    blocked.append('base_linear')
                if angular != 0.0 and 'base_angular' not in blocked:
                    blocked.append('base_angular')
                reasons.extend(message for axis, message in combined if axis == 'base')
                linear = 0.0
                angular = 0.0
            if any(axis == 'arm' for axis, _ in combined) and active_arm:
                if 'arm' not in blocked:
                    blocked.append('arm')
                reasons.extend(message for axis, message in combined if axis == 'arm')
                arm_linear = [0.0, 0.0, 0.0]
                arm_angular = [0.0, 0.0, 0.0]

        return SafetyDecision(
            linear, angular, arm_linear, arm_angular,
            blocked, list(dict.fromkeys(reasons)))
