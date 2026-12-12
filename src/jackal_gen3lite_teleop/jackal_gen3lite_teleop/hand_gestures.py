import math
import time
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from jackal_gen3lite_teleop.hand_backend import HandObservation

FINGER_NAMES = ('thumb', 'index', 'middle', 'ring', 'pinky')
FINGER_JOINTS = {
    'thumb': (2, 3, 4),
    'index': (5, 6, 8),
    'middle': (9, 10, 12),
    'ring': (13, 14, 16),
    'pinky': (17, 18, 20),
}

AXIS_PATTERNS = {
    (0, 1, 0, 0, 0): 'x',
    (0, 1, 1, 0, 0): 'y',
    (0, 1, 1, 1, 0): 'z',
    (0, 1, 1, 1, 1): 'roll',
    (1, 1, 1, 1, 1): 'pitch',
    (1, 1, 0, 0, 0): 'yaw',
}

AXIS_NAMES = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')


@dataclass
class GestureCommand:
    base_linear: float = 0.0
    base_angular: float = 0.0
    arm_axis: str | None = None
    arm_value: float = 0.0
    gripper: str | None = None
    stop_all: bool = False
    debug: dict = field(default_factory=dict)


def angle_deg(a, b):
    length = float(np.linalg.norm(a) * np.linalg.norm(b))
    if length < 1e-9:
        return 0.0
    cosine = float(np.clip(np.dot(a, b) / length, -1.0, 1.0))
    return math.degrees(math.acos(cosine))


def palm_center(observation):
    points = observation.landmarks
    return (points[0, :2] + points[9, :2]) * 0.5


def hand_size_px(observation):
    points = observation.pixels()
    return float(np.linalg.norm(points[9, :2] - points[0, :2]))


def finger_extended(points, name):
    mcp, pip, tip = FINGER_JOINTS[name]
    wrist = points[0, :2]
    size = float(np.linalg.norm(points[9, :2] - wrist))
    if size < 1e-9:
        return False

    angle = angle_deg(points[mcp, :2] - points[pip, :2], points[tip, :2] - points[pip, :2])
    if name == 'thumb':
        spread = float(np.linalg.norm(points[tip, :2] - points[5, :2])) / size
        return angle > 140.0 and spread > 0.55

    reach = float(np.linalg.norm(points[tip, :2] - wrist))
    reach_pip = float(np.linalg.norm(points[pip, :2] - wrist))
    return angle > 150.0 and reach > reach_pip * 1.02


def extended_fingers(observation):
    points = observation.pixels()
    return tuple(int(finger_extended(points, name)) for name in FINGER_NAMES)


def finger_count(observation):
    return sum(extended_fingers(observation))


class GestureClassifier:
    def __init__(
        self,
        base_deadzone=0.04,
        base_range=0.20,
        arm_deadzone=0.05,
        confirm_frames=2,
        lost_timeout=0.15,
        min_score=0.5,
        pinch_close=0.35,
        pinch_open=0.60,
        smooth_alpha=0.5,
        sign_mode='height',
        palm_sign=1.0,
        auto_calibrate=True,
    ):
        self.base_deadzone = float(base_deadzone)
        self.base_range = float(base_range)
        self.arm_deadzone = float(arm_deadzone)
        self.confirm_frames = max(1, int(confirm_frames))
        self.lost_timeout = float(lost_timeout)
        self.min_score = float(min_score)
        self.pinch_close = float(pinch_close)
        self.pinch_open = float(pinch_open)
        self.smooth_alpha = float(smooth_alpha)
        self.sign_mode = sign_mode
        self.palm_sign = float(palm_sign)
        self.auto_calibrate = bool(auto_calibrate)

        self.base_neutral = None
        self.arm_neutral_y = None
        self.right_center = None
        self.left_center = None
        self.right_last_seen = 0.0
        self.left_last_seen = 0.0
        self.pinch_history = deque(maxlen=self.confirm_frames)
        self.axis_history = deque(maxlen=self.confirm_frames)
        self.gripper_state = 'open'
        self.last_base_linear = 0.0
        self.last_base_angular = 0.0
        self.last_arm_axis = None
        self.last_arm_value = 0.0

    def reset(self):
        self.base_neutral = None
        self.arm_neutral_y = None
        self.right_center = None
        self.left_center = None
        self.right_last_seen = 0.0
        self.left_last_seen = 0.0
        self.pinch_history.clear()
        self.axis_history.clear()
        self.gripper_state = 'open'
        self.last_base_linear = 0.0
        self.last_base_angular = 0.0
        self.last_arm_axis = None
        self.last_arm_value = 0.0

    def calibrate(self, hands):
        left, right = self.select_hands(hands)
        if right is not None:
            center = palm_center(right)
            self.base_neutral = center.copy()
            self.right_center = center.copy()
        if left is not None:
            center = palm_center(left)
            self.arm_neutral_y = float(center[1])
            self.left_center = center.copy()
        return self.calibrated

    @property
    def calibrated(self):
        return self.base_neutral is not None and self.arm_neutral_y is not None

    def select_hands(self, hands):
        left = None
        right = None
        for observation in hands:
            if observation.score < self.min_score:
                continue
            if observation.label == 'Right':
                if right is None or observation.score > right.score:
                    right = observation
            elif observation.label == 'Left':
                if left is None or observation.score > left.score:
                    left = observation
        return left, right

    def update(self, hands, now=None):
        if now is None:
            now = time.monotonic()

        left, right = self.select_hands(hands)
        command = GestureCommand()
        debug = {
            'left': left is not None,
            'right': right is not None,
            'left_fingers': None,
            'right_fingers': None,
            'pinch': None,
            'base_dx': 0.0,
            'base_dy': 0.0,
        }

        command.base_linear, command.base_angular, command.gripper = self.update_right(
            right, now, debug
        )
        command.arm_axis, command.arm_value = self.update_left(left, now, debug)

        both_lost = (
            right is None
            and left is None
            and now - max(self.right_last_seen, self.left_last_seen) > self.lost_timeout
        )
        both_fists = (
            right is not None
            and left is not None
            and sum(debug['right_fingers'] or ()) == 0
            and sum(debug['left_fingers'] or ()) == 0
        )
        if both_lost or both_fists:
            command.base_linear = 0.0
            command.base_angular = 0.0
            command.arm_axis = None
            command.arm_value = 0.0
            command.gripper = None
            command.stop_all = True

        debug['stop_all'] = command.stop_all
        debug['gripper_state'] = self.gripper_state
        command.debug = debug
        return command

    def update_right(self, right, now, debug):
        linear = 0.0
        angular = 0.0
        gripper = None

        if right is None:
            if now - self.right_last_seen <= self.lost_timeout:
                return self.last_base_linear, self.last_base_angular, None
            self.right_center = None
            self.last_base_linear = 0.0
            self.last_base_angular = 0.0
            return 0.0, 0.0, None

        self.right_last_seen = now
        center = palm_center(right)
        self.right_center = self.smooth(self.right_center, center)
        if self.base_neutral is None:
            if self.auto_calibrate:
                self.base_neutral = self.right_center.copy()
            else:
                return 0.0, 0.0, None

        fingers = extended_fingers(right)
        debug['right_fingers'] = fingers

        dx = float(self.right_center[0] - self.base_neutral[0])
        dy = float(self.base_neutral[1] - self.right_center[1])
        debug['base_dx'] = dx
        debug['base_dy'] = dy

        linear = self.axis(dy, self.base_deadzone, self.base_range)
        angular = -self.axis(dx, self.base_deadzone, self.base_range)

        if sum(fingers) == 0:
            linear = 0.0
            angular = 0.0

        pinch = right.pinch_distance() / max(hand_size_px(right), 1e-9)
        debug['pinch'] = pinch
        gripper = self.update_gripper(pinch)

        self.last_base_linear = linear
        self.last_base_angular = angular
        return linear, angular, gripper

    def update_left(self, left, now, debug):
        if left is None:
            if now - self.left_last_seen <= self.lost_timeout:
                return self.last_arm_axis, self.last_arm_value
            self.left_center = None
            self.axis_history.clear()
            self.last_arm_axis = None
            self.last_arm_value = 0.0
            return None, 0.0

        self.left_last_seen = now
        center = palm_center(left)
        self.left_center = self.smooth(self.left_center, center)

        fingers = extended_fingers(left)
        debug['left_fingers'] = fingers
        axis = AXIS_PATTERNS.get(fingers)
        self.axis_history.append(axis)
        axis = self.stable_axis()

        if axis is None:
            self.last_arm_axis = None
            self.last_arm_value = 0.0
            return None, 0.0

        if self.sign_mode == 'palm':
            normal = left.palm_normal()
            up = -float(normal[1]) * self.palm_sign
            if up > 0.25:
                value = 1.0
            elif up < -0.25:
                value = -1.0
            else:
                value = 0.0
        else:
            if self.arm_neutral_y is None:
                if self.auto_calibrate:
                    self.arm_neutral_y = float(self.left_center[1])
                return None, 0.0
            offset = float(self.arm_neutral_y - self.left_center[1])
            if offset > self.arm_deadzone:
                value = 1.0
            elif offset < -self.arm_deadzone:
                value = -1.0
            else:
                value = 0.0

        self.last_arm_axis = axis
        self.last_arm_value = value
        return axis, value

    def update_gripper(self, pinch):
        self.pinch_history.append(pinch)
        if len(self.pinch_history) < self.confirm_frames:
            return None
        value = float(np.mean(self.pinch_history))
        if value < self.pinch_close and self.gripper_state != 'close':
            self.gripper_state = 'close'
            return 'close'
        if value > self.pinch_open and self.gripper_state != 'open':
            self.gripper_state = 'open'
            return 'open'
        return None

    def stable_axis(self):
        if len(self.axis_history) < self.confirm_frames:
            return None
        first = self.axis_history[0]
        if all(value == first for value in self.axis_history):
            return first
        return None

    def smooth(self, previous, current):
        if previous is None:
            return current.copy()
        alpha = float(np.clip(self.smooth_alpha, 0.0, 1.0))
        return alpha * current + (1.0 - alpha) * previous

    @staticmethod
    def axis(offset, deadzone, full_range):
        if abs(offset) <= deadzone:
            return 0.0
        span = max(full_range - deadzone, 1e-6)
        magnitude = min(1.0, (abs(offset) - deadzone) / span)
        return math.copysign(magnitude, offset)
