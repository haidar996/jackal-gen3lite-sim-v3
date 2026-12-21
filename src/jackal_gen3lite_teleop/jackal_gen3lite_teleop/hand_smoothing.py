import math


class AxisSmoother:
    def __init__(self, tau, max_accel, deadband):
        self.tau = max(float(tau), 1e-3)
        self.max_accel = max(float(max_accel), 0.0)
        self.deadband = max(float(deadband), 0.0)
        self.value = 0.0

    def reset(self):
        self.value = 0.0

    def update(self, target, dt):
        if abs(target) < self.deadband:
            target = 0.0
        dt = min(max(float(dt), 0.0), 0.2)
        if dt <= 0.0:
            return self.value
        alpha = 1.0 - math.exp(-dt / self.tau)
        wanted = self.value + alpha * (target - self.value)
        step = self.max_accel * dt
        delta = max(-step, min(step, wanted - self.value))
        self.value += delta
        if abs(self.value) < self.deadband and target == 0.0:
            self.value = 0.0
        return self.value


class MotionSmoother:
    def __init__(self, tau,
                 base_linear_accel, base_angular_accel,
                 arm_linear_accel, arm_angular_accel,
                 base_linear_deadband, base_angular_deadband,
                 arm_linear_deadband, arm_angular_deadband):
        self.base_linear = AxisSmoother(tau, base_linear_accel, base_linear_deadband)
        self.base_angular = AxisSmoother(tau, base_angular_accel, base_angular_deadband)
        self.arm_linear = [
            AxisSmoother(tau, arm_linear_accel, arm_linear_deadband) for _ in range(3)]
        self.arm_angular = [
            AxisSmoother(tau, arm_angular_accel, arm_angular_deadband) for _ in range(3)]
        self.last_time = None

    def reset(self):
        self.base_linear.reset()
        self.base_angular.reset()
        for smoother in self.arm_linear:
            smoother.reset()
        for smoother in self.arm_angular:
            smoother.reset()
        self.last_time = None

    def cut(self, blocked):
        if 'base_linear' in blocked:
            self.base_linear.reset()
        if 'base_angular' in blocked:
            self.base_angular.reset()
        if 'arm' in blocked:
            for smoother in self.arm_linear:
                smoother.reset()
            for smoother in self.arm_angular:
                smoother.reset()

    def update(self, now, base_linear, base_angular, arm_linear, arm_angular):
        if self.last_time is None:
            dt = 0.0
        else:
            dt = now - self.last_time
        self.last_time = now
        return (
            self.base_linear.update(base_linear, dt),
            self.base_angular.update(base_angular, dt),
            [self.arm_linear[index].update(arm_linear[index], dt) for index in range(3)],
            [self.arm_angular[index].update(arm_angular[index], dt) for index in range(3)],
        )
